// 4-group R3 verification suite for AI-TEACH-01-SH07:
// Hardened 64-Corner Pose-Envelope Verification (D1-A mandatory T1 & REQUIRED_VERIFIED_WORLD,
// D2-A rigid SE(3) workpiece_frame_id corner world transformation with fixed fixtures/clamps/tables).
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/exec/BurstProgramIr.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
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
#include <cstdio>
#include <iostream>
#include <limits>
#include <random>
#include <set>
#include <string>
#include <type_traits>
#include <vector>

namespace robotcontroller::planning {
namespace {

using namespace robotcontroller::exec;

static_assert(std::is_aggregate_v<EnvelopeVerificationContext>);
static_assert(noexcept(BuildShiftedTeachingCornerWorld(
    std::declval<const TeachingWorldSnapshot&>(), std::declval<std::string_view>(),
    std::declval<const std::array<double, 16>&>(), std::declval<const std::array<double, 16>&>(),
    std::declval<const TeachingWorldValidationPolicy&>(), std::declval<TeachingWorldHandle&>(), nullptr)));
static_assert(noexcept(VerifyTeachingEnvelopeOffline(
    std::declval<const std::shared_ptr<const TeachingPreviewContext>&>(), std::declval<const BurstProgramIr&>(),
    nullptr, std::declval<TeachingEnvelopeReport&>(), nullptr)));

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr uint64_t kCapNs = 5000000000ULL;
constexpr uint64_t kSnapTsNs = 1000000000ULL;
constexpr const char* kPreviewSha = "cccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccc";

std::string FixturePath(const char* rel) {
    return std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/" + rel;
}

std::array<double, 16> MakeSe3Deg(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy_deg) noexcept {
    const double r = rpy_deg[0] * kDegToRad, p = rpy_deg[1] * kDegToRad, y = rpy_deg[2] * kDegToRad;
    const double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p), cy = std::cos(y), sy = std::sin(y);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0],
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1],
            -sp, cp * sr, cp * cr, xyz[2], 0.0, 0.0, 0.0, 1.0};
}

std::array<double, 16> MulSe3(const std::array<double, 16>& a, const std::array<double, 16>& b) noexcept {
    std::array<double, 16> c{};
    for (std::size_t r = 0u; r < 4u; ++r)
        for (std::size_t k = 0u; k < 4u; ++k)
            for (std::size_t j = 0u; j < 4u; ++j) c[r * 4u + j] += a[r * 4u + k] * b[k * 4u + j];
    c[12] = c[13] = c[14] = 0.0; c[15] = 1.0; return c;
}

struct EnvelopeRig {
    robotcore::config::RobotPackage pkg{};
    TeachingPreviewToolFrame tool{};
    jobs::ToolFrameSnapshot tool_snap{};
    std::array<double, 11> q_home{};
    std::array<double, 3> xyz_home{}, rpy_home{};
    std::array<double, 16> nominal_wp_tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    TeachingSkillCatalogHandle catalog{};
    TeachingApprovedAssetsHandle assets{};
    nlohmann::json base_world_json{};
    TeachingWorldHandle world{};
    LoweredTeachingProgram lowered{};
    std::string init_error{};

    bool Init() {
        const auto ls = robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg);
        if (!ls.ok) { init_error = std::string("LoadRobotPackage: ") + ls.message; return false; }
        tool.tcp_id = "torch_std"; tool.frame_id = "base";
        tool.tcp_xyz_mm = pkg.safety.tcp_xyz_mm;
        tool.tcp_rpy_rad = pkg.safety.tcp_rpy_rad;
        tool_snap = {tool.tcp_id, tool.frame_id, tool.tcp_xyz_mm, tool.tcp_rpy_rad};
        q_home = BuildPackageHomeJoints11(pkg);
        if (!ComputeAuthoritativeTcpPose11(pkg, tool_snap, q_home, xyz_home, rpy_home)) { init_error = "FK failed"; return false; }
        nominal_wp_tf = {1.0, 0.0, 0.0, xyz_home[0], 0.0, 1.0, 0.0, xyz_home[1], 0.0, 0.0, 1.0, xyz_home[2], 0.0, 0.0, 0.0, 1.0};

        base_world_json = nlohmann::json{
            {"schema_version", "semantic-world/1.0"}, {"world_id", "cell_sh07_sim"}, {"world_kind", "sim"},
            {"revision", 42}, {"calibration_revision", 7},
            {"provenance", {{"source", "SIM_FIXTURE"}, {"clock_domain", "SIMULATION"}, {"source_id", "sh07_sim_v1"}}},
            {"snapshot", {
                {"schema_version", "world-snapshot/0.1"}, {"ts_ns", kSnapTsNs}, {"scene_revision", 42}, {"producer", "sim_fixture"},
                {"units", {{"length", "mm"}, {"angle", "rad"}}},
                {"frames", nlohmann::json::array({{{"frame_id", "wp_b22"}, {"parent_id", "base"},
                    {"transform_parent_to_frame", {1.0, 0.0, 0.0, xyz_home[0], 0.0, 1.0, 0.0, xyz_home[1], 0.0, 0.0, 1.0, xyz_home[2], 0.0, 0.0, 0.0, 1.0}}}})},
                {"obstacles", nlohmann::json::array({
                    {{"obstacle_id", "obb_part_A"}, {"frame_id", "wp_b22"}, {"kind", "workpiece"}, {"center_mm", {10.0, 0.0, 140.0}}, {"half_extents_mm", {20.0, 15.0, 6.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}},
                    {{"obstacle_id", "obb_fixture_B"}, {"frame_id", "base"}, {"kind", "fixture"}, {"center_mm", {2500.0, 2500.0, 460.0}}, {"half_extents_mm", {70.0, 50.0, 15.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}},
                    {{"obstacle_id", "obb_clamp_C"}, {"frame_id", "base"}, {"kind", "keepout"}, {"center_mm", {2535.0, 2530.0, 500.0}}, {"half_extents_mm", {12.0, 12.0, 22.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}},
                    {{"obstacle_id", "obb_table_T"}, {"frame_id", "base"}, {"kind", "table"}, {"center_mm", {2500.0, -2500.0, 200.0}}, {"half_extents_mm", {200.0, 200.0, 20.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}}
                })}
            }},
            {"workpieces", nlohmann::json::array({{{"object_id", "part_A"}, {"frame_id", "wp_b22"}, {"obstacle_id", "obb_part_A"}}})},
            {"fixtures", nlohmann::json::array({{{"object_id", "fixture_B"}, {"frame_id", "base"}, {"obstacle_id", "obb_fixture_B"}}})},
            {"clamps", nlohmann::json::array({{{"object_id", "clamp_C"}, {"frame_id", "base"}, {"obstacle_id", "obb_clamp_C"}}})},
            {"seams", nlohmann::json::array({
                {{"seam_id", "S1"}, {"workpiece_id", "part_A"}, {"frame_id", "wp_b22"},
                 {"path_ref", "path_S1_v1"}, {"entry_pose_ref", "S1_entry"}, {"exit_pose_ref", "S1_exit"},
                 {"approved_recipe_ids", nlohmann::json::array({"mig_steel", "mig_steel_alt"})}},
                {{"seam_id", "S2"}, {"workpiece_id", "part_A"}, {"frame_id", "wp_b22"},
                 {"path_ref", "path_S2_v1"}, {"entry_pose_ref", "S2_entry"}, {"exit_pose_ref", "S2_exit"},
                 {"approved_recipe_ids", nlohmann::json::array({"mig_steel_alt"})}}
            })}
        };

        std::string det;
        if (!BuildWorld(base_world_json, world, &det)) { init_error = "World: " + det; return false; }
        if (BuildDefaultWeldingMvpCatalog(catalog, &det) != TeachingCatalogStatus::OK) { init_error = "Catalog: " + det; return false; }

        TeachingApprovedAssetsInput ai{};
        welding::WeldRecipe rec{};
        rec.recipe_id = "mig_steel"; rec.wire_feed_mm_min = 6000.0; rec.voltage_v = 20.5; rec.current_a = 175.0;
        rec.travel_speed_mm_s = 80.0; rec.preflow_ns = 50000000ULL; rec.ignition_timeout_ns = 100000000ULL;
        rec.postflow_ns = 60000000ULL; rec.stale_feedback_ns = 15000000ULL;
        ai.recipes.push_back(rec);
        auto rec2 = rec; rec2.recipe_id = "mig_steel_alt"; rec2.travel_speed_mm_s = 60.0;
        ai.recipes.push_back(rec2);

        ai.poses.push_back({"S1_entry", "wp_b22", {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 100.0});
        ai.poses.push_back({"S1_exit", "wp_b22", {18.0, 0.0, 8.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 100.0});
        ai.paths.push_back({"path_S1_v1", "wp_b22", {
            {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {12.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {18.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}
        }});
        ai.poses.push_back({"S2_entry", "wp_b22", {18.0, 5.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 100.0});
        ai.poses.push_back({"S2_exit", "wp_b22", {8.0, 5.0, 8.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 100.0});
        ai.paths.push_back({"path_S2_v1", "wp_b22", {
            {18.0, 5.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
            {8.0, 5.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}
        }});

        if (BuildVerifiedTeachingApprovedAssets(ai, assets, &pkg.safety, &det) != TeachingCatalogStatus::OK) { init_error = "Assets: " + det; return false; }
        if (!LowerOneSeam(world, lowered, &det)) { init_error = "Lower: " + det; return false; }
        return true;
    }

    static bool BuildWorld(const nlohmann::json& j, TeachingWorldHandle& out_w, std::string* det = nullptr) {
        TeachingWorldValidationPolicy pol{}; pol.require_sim_phase1 = true; pol.require_fixture = true; pol.require_clamp = true;
        return BuildVerifiedTeachingWorldSnapshot(j.dump(), kCapNs, pol, out_w, det) == TeachingWorldStatus::OK;
    }

    bool LowerOneSeam(const TeachingWorldHandle& w, LoweredTeachingProgram& out_p, std::string* det = nullptr) const {
        const nlohmann::json sf{
            {"schema_version", "semantic-skill-flow/1.0"}, {"world_id", w->world_id}, {"world_revision", w->revision},
            {"catalog_id", catalog->catalog_id}, {"catalog_revision", catalog->revision},
            {"nodes", nlohmann::json::array({
                {{"node_id", "s1"}, {"skill_id", "SelectSeam"}, {"version", "1.0"}, {"args", {{"workpiece_ref", "part_A"}, {"seam_ref", "S1"}, {"recipe_ref", "mig_steel"}}}},
                {{"node_id", "s2"}, {"skill_id", "MoveToApprovedPose"}, {"version", "1.0"}, {"args", {{"pose_ref", "S1_entry"}}}},
                {{"node_id", "s3"}, {"skill_id", "FollowSeam"}, {"version", "1.0"}, {"args", {{"seam_ref", "S1"}}}},
                {{"node_id", "s4"}, {"skill_id", "MoveToApprovedPose"}, {"version", "1.0"}, {"args", {{"pose_ref", "S1_exit"}}}}
            })}
        };
        return ResolveAndLowerSemanticSkillFlow(sf.dump(), *w, *catalog, *assets, SemanticLoweringOptions{}, out_p, det) == SemanticResolveStatus::OK;
    }

    bool LowerTwoSeams(const TeachingWorldHandle& w, LoweredTeachingProgram& out_p, std::string* det = nullptr) const {
        const nlohmann::json sf{
            {"schema_version", "semantic-skill-flow/1.0"}, {"world_id", w->world_id}, {"world_revision", w->revision},
            {"catalog_id", catalog->catalog_id}, {"catalog_revision", catalog->revision},
            {"nodes", nlohmann::json::array({
                {{"node_id", "s1"}, {"skill_id", "SelectSeam"}, {"version", "1.0"}, {"args", {{"workpiece_ref", "part_A"}, {"seam_ref", "S1"}, {"recipe_ref", "mig_steel"}}}},
                {{"node_id", "s2"}, {"skill_id", "MoveToApprovedPose"}, {"version", "1.0"}, {"args", {{"pose_ref", "S1_entry"}}}},
                {{"node_id", "s3"}, {"skill_id", "FollowSeam"}, {"version", "1.0"}, {"args", {{"seam_ref", "S1"}}}},
                {{"node_id", "s4"}, {"skill_id", "MoveToApprovedPose"}, {"version", "1.0"}, {"args", {{"pose_ref", "S1_exit"}}}},
                {{"node_id", "s5"}, {"skill_id", "SelectSeam"}, {"version", "1.0"}, {"args", {{"workpiece_ref", "part_A"}, {"seam_ref", "S2"}, {"recipe_ref", "mig_steel_alt"}}}},
                {{"node_id", "s6"}, {"skill_id", "MoveToApprovedPose"}, {"version", "1.0"}, {"args", {{"pose_ref", "S2_entry"}}}},
                {{"node_id", "s7"}, {"skill_id", "FollowSeam"}, {"version", "1.0"}, {"args", {{"seam_ref", "S2"}}}},
                {{"node_id", "s8"}, {"skill_id", "MoveToApprovedPose"}, {"version", "1.0"}, {"args", {{"pose_ref", "S2_exit"}}}}
            })}
        };
        return ResolveAndLowerSemanticSkillFlow(sf.dump(), *w, *catalog, *assets, SemanticLoweringOptions{}, out_p, det) == SemanticResolveStatus::OK;
    }

    TeachingPreviewContextInput MakeContextInput(TeachingWorldHandle w = nullptr,
                                                 TeachingPreviewPoseEnvelope env = {6.0, 6.0, 4.0, 2.0, 2.0, 3.0}) const {
        TeachingPreviewContextInput in{};
        in.world = w ? w : world;
        in.catalog = catalog;
        in.assets = assets;
        in.package = pkg;
        in.tool = tool;
        in.start_q11 = q_home;
        in.nominal_T_base_workpiece = nominal_wp_tf;
        in.envelope = env;
        in.payload_velocity_scale = 1.0;
        in.payload_accel_jerk_scale = 1.0;
        in.payload_verified = true;
        in.pins.robot_model_id = pkg.kinematics.name;
        in.pins.tcp_id = tool.tcp_id;
        in.pins.workpiece_frame_id = "wp_b22";
        in.pins.sensor_calibration_id = "calib_sh07_v1";
        in.pins.payload_id = "payload_torch_std";
        in.pins.tcp_revision = 1ULL;
        in.pins.workpiece_frame_revision = 1ULL;
        in.pins.sensor_calib_revision = 7ULL;
        in.pins.workspace_zones_revision = 1ULL;
        in.pins.payload_revision = 1ULL;
        in.pins.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
        return in;
    }

    SkillTemplateManifest MakeTemplateManifest(const std::string& sf_json, AllowedPoseEnvelope env = {6.0, 6.0, 4.0, 2.0, 2.0, 3.0}) const {
        SkillTemplateManifest m{};
        m.schema_version = kSkillTemplateSchemaV10;
        m.template_id = "sh07_tpl_v1";
        m.skill_flow_json = sf_json;
        m.robot_model_id = pkg.kinematics.name;
        m.tcp_id = tool.tcp_id; m.tcp_revision = 1ULL;
        m.workpiece_frame_id = "wp_b22"; m.workpiece_frame_revision = 1ULL;
        m.sensor_calibration_id = "calib_sh07_v1"; m.sensor_calib_revision = 7ULL;
        m.workspace_zones_revision = 1ULL;
        m.payload_id = "payload_torch_std"; m.payload_revision = 1ULL;
        m.approved_perception_model_hashes = {std::string(64u, 'a')};
        m.allowed_pose_envelope = env;
        return m;
    }

    static TeachingWorldRuntimeCheck MakeWorldCheck(const TeachingWorldSnapshot& w) {
        TeachingWorldRuntimeCheck c{};
        c.require_sim_phase1 = true; c.require_fixture = true; c.require_clamp = true;
        c.expected_revision = w.revision; c.expected_calibration_revision = w.calibration_revision;
        c.expected_world_id = w.world_id; c.expected_world_sha256 = w.world_sha256;
        c.expected_snapshot_sha256 = w.snapshot_sha256; c.expected_scene_geometry_hash = w.scene_geometry_hash;
        c.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
        return c;
    }
};

// ============================================================================
// GROUP 1: UNIT TESTS (D1-A, D2-A, Corner Collisions, Zones, Branch/IK, Recipes, §4.8.1)
// ============================================================================

TEST(TeachingEnvelopeR3Test, UnitCornerWorldBuilderRigidSe3MultiHopFixedImmobilityAndTopologyRejects) {
    EnvelopeRig rig{};
    ASSERT_TRUE(rig.Init()) << rig.init_error;

    // 1. Multi-hop frame graph: base -> table_frame -> wp_b22 -> sub_jig (2 workpiece OBBs move; fixture/clamp/table stay fixed)
    const auto t_base_table = MakeSe3Deg({100.0, -50.0, 20.0}, {0.0, 0.0, 15.0});
    std::array<double, 16> inv_table{}; double terr = 1.0;
    ASSERT_TRUE(adapters::VerifyRigidTransformAndInverse(t_base_table, inv_table, terr));
    const auto t_table_wp = MulSe3(inv_table, rig.nominal_wp_tf);
    const auto t_wp_sub = MakeSe3Deg({15.0, -10.0, 5.0}, {5.0, -3.0, 10.0});
    auto arr16 = [](const std::array<double, 16>& m) {
        nlohmann::json a = nlohmann::json::array();
        for (double v : m) a.push_back(v == 0.0 ? 0.0 : v);
        return a;
    };

    auto multi_j = rig.base_world_json;
    multi_j["snapshot"]["frames"] = nlohmann::json::array({
        {{"frame_id", "table_frame"}, {"parent_id", "base"}, {"transform_parent_to_frame", arr16(t_base_table)}},
        {{"frame_id", "wp_b22"}, {"parent_id", "table_frame"}, {"transform_parent_to_frame", arr16(t_table_wp)}},
        {{"frame_id", "sub_jig"}, {"parent_id", "wp_b22"}, {"transform_parent_to_frame", arr16(t_wp_sub)}}
    });
    multi_j["snapshot"]["obstacles"].push_back({
        {"obstacle_id", "obb_part_sub"}, {"frame_id", "sub_jig"}, {"kind", "workpiece"},
        {"center_mm", {5.0, 8.0, -4.0}}, {"half_extents_mm", {12.0, 10.0, 5.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}});
    multi_j["workpieces"].push_back({{"object_id", "part_sub"}, {"frame_id", "sub_jig"}, {"obstacle_id", "obb_part_sub"}});
    // Attach table obstacle to table_frame (ancestor of wp_b22, NOT inside wp_b22 subtree -> MUST stay fixed!)
    multi_j["snapshot"]["obstacles"][3]["frame_id"] = "table_frame";

    TeachingWorldHandle multi_w; std::string det;
    ASSERT_TRUE(EnvelopeRig::BuildWorld(multi_j, multi_w, &det)) << det;

    const auto t_delta = MakeSe3Deg({12.0, -9.0, 6.0}, {3.0, -2.5, 4.5});
    const auto t_corner = MulSe3(rig.nominal_wp_tf, t_delta);
    TeachingWorldValidationPolicy wpol{}; wpol.require_sim_phase1 = true; wpol.require_fixture = true; wpol.require_clamp = true;
    wpol.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
    TeachingWorldHandle cw;
    ASSERT_TRUE(BuildShiftedTeachingCornerWorld(*multi_w, "wp_b22", rig.nominal_wp_tf, t_corner, wpol, cw, &det)) << det;
    ASSERT_NE(cw, nullptr);
    EXPECT_TRUE(VerifyTeachingWorldDigestIntegrity(*cw));
    EXPECT_NE(cw->world_sha256, multi_w->world_sha256);
    EXPECT_NE(cw->snapshot_sha256, multi_w->snapshot_sha256);
    EXPECT_NE(cw->scene_geometry_hash, multi_w->scene_geometry_hash);
    EXPECT_EQ(cw->captured_ns, multi_w->captured_ns);
    EXPECT_EQ(cw->snapshot_ts_ns, multi_w->snapshot_ts_ns);
    EXPECT_EQ(cw->revision, multi_w->revision);
    EXPECT_EQ(cw->calibration_revision, multi_w->calibration_revision);

    // Independent mathematical check of every obstacle in base frame
    std::array<double, 16> inv_nom{}; double nerr = 1.0;
    ASSERT_TRUE(adapters::VerifyRigidTransformAndInverse(rig.nominal_wp_tf, inv_nom, nerr));
    const auto t_shift = MulSe3(t_corner, inv_nom);
    ASSERT_EQ(cw->collision_view.obstacles_base.size(), multi_w->collision_view.obstacles_base.size());
    for (std::size_t i = 0u; i < multi_w->obstacles.size(); ++i) {
        const auto& nb = multi_w->collision_view.obstacles_base[i];
        const auto& cb = cw->collision_view.obstacles_base[i];
        if (nb.kind != "workpiece") {
            for (std::size_t k = 0u; k < 3u; ++k) EXPECT_NEAR(cb.center_base_mm[k], nb.center_base_mm[k], 1.0e-12) << nb.obstacle_id;
            for (std::size_t k = 0u; k < 9u; ++k) EXPECT_NEAR(cb.rot_base_from_local[k], nb.rot_base_from_local[k], 1.0e-12) << nb.obstacle_id;
        } else {
            double moved_mm = 0.0;
            for (std::size_t r = 0u; r < 3u; ++r) {
                const double ec = t_shift[4u * r + 3u] + t_shift[4u * r] * nb.center_base_mm[0] +
                                  t_shift[4u * r + 1u] * nb.center_base_mm[1] + t_shift[4u * r + 2u] * nb.center_base_mm[2];
                EXPECT_NEAR(cb.center_base_mm[r], ec, 1.0e-9) << nb.obstacle_id;
                moved_mm += std::fabs(cb.center_base_mm[r] - nb.center_base_mm[r]);
                for (std::size_t c = 0u; c < 3u; ++c) {
                    const double er = t_shift[4u * r] * nb.rot_base_from_local[c] +
                                      t_shift[4u * r + 1u] * nb.rot_base_from_local[3u + c] +
                                      t_shift[4u * r + 2u] * nb.rot_base_from_local[6u + c];
                    EXPECT_NEAR(cb.rot_base_from_local[3u * r + c], er, 1.0e-9) << nb.obstacle_id;
                }
            }
            EXPECT_GT(moved_mm, 1.0) << nb.obstacle_id;
        }
    }

    // 2. Topology & security negative controls (100% fail-closed)
    auto expect_shift_fail = [&](const TeachingWorldSnapshot& w, std::string_view fid,
                                 const std::array<double, 16>& tnom, const std::array<double, 16>& tcor, const char* label) {
        TeachingWorldHandle out_cw; std::string err;
        EXPECT_FALSE(BuildShiftedTeachingCornerWorld(w, fid, tnom, tcor, wpol, out_cw, &err)) << label;
        EXPECT_EQ(out_cw, nullptr) << label;
        EXPECT_FALSE(err.empty()) << label;
    };

    expect_shift_fail(*rig.world, "base", rig.nominal_wp_tf, t_corner, "wp_frame_is_base");
    expect_shift_fail(*rig.world, "CON", rig.nominal_wp_tf, t_corner, "wp_frame_dos_device");
    expect_shift_fail(*rig.world, "missing_wp", rig.nominal_wp_tf, t_corner, "wp_frame_missing");
    { auto bad_nom = rig.nominal_wp_tf; bad_nom[3] += 1.0; expect_shift_fail(*rig.world, "wp_b22", bad_nom, t_corner, "nom_tf_mismatch"); }
    { auto bad_cor = t_corner; bad_cor[0] = 2.0; expect_shift_fail(*rig.world, "wp_b22", rig.nominal_wp_tf, bad_cor, "non_rigid_corner"); }
    { auto bad_cor = t_corner; bad_cor[0] = -bad_cor[0]; bad_cor[4] = -bad_cor[4]; bad_cor[8] = -bad_cor[8]; expect_shift_fail(*rig.world, "wp_b22", rig.nominal_wp_tf, bad_cor, "reflection_det_neg1"); }
    { auto bad_cor = t_corner; bad_cor[3] = std::numeric_limits<double>::quiet_NaN(); expect_shift_fail(*rig.world, "wp_b22", rig.nominal_wp_tf, bad_cor, "nan_corner"); }
    { auto bad_w = *rig.world; bad_w.world_sha256[0] = (bad_w.world_sha256[0] == '0') ? '1' : '0'; expect_shift_fail(bad_w, "wp_b22", rig.nominal_wp_tf, t_corner, "tampered_world_sha"); }

    // Fixed fixture attached to wp_b22 -> REJECT!
    {
        auto j = rig.base_world_json;
        j["snapshot"]["obstacles"][1]["frame_id"] = "wp_b22";
        j["fixtures"][0]["frame_id"] = "wp_b22";
        TeachingWorldHandle w; ASSERT_TRUE(EnvelopeRig::BuildWorld(j, w, &det)) << det;
        expect_shift_fail(*w, "wp_b22", rig.nominal_wp_tf, t_corner, "fixture_on_wp_frame");
    }
    // Fixed clamp attached to wp_b22 -> REJECT!
    {
        auto j = rig.base_world_json;
        j["snapshot"]["obstacles"][2]["frame_id"] = "wp_b22";
        j["clamps"][0]["frame_id"] = "wp_b22";
        TeachingWorldHandle w; ASSERT_TRUE(EnvelopeRig::BuildWorld(j, w, &det)) << det;
        expect_shift_fail(*w, "wp_b22", rig.nominal_wp_tf, t_corner, "clamp_on_wp_frame");
    }
    // Table obstacle attached to child frame of wp_b22 -> REJECT!
    {
        auto j = multi_j;
        j["snapshot"]["obstacles"][3]["frame_id"] = "sub_jig";
        TeachingWorldHandle w; ASSERT_TRUE(EnvelopeRig::BuildWorld(j, w, &det)) << det;
        expect_shift_fail(*w, "wp_b22", rig.nominal_wp_tf, t_corner, "table_on_wp_child_frame");
    }
    // Workpiece attached directly to base -> REJECT!
    {
        auto j = rig.base_world_json;
        j["snapshot"]["obstacles"][0]["frame_id"] = "base";
        j["workpieces"][0]["frame_id"] = "base";
        j["seams"][0]["frame_id"] = "base";
        j["seams"][1]["frame_id"] = "base";
        TeachingWorldHandle w; ASSERT_TRUE(EnvelopeRig::BuildWorld(j, w, &det)) << det;
        expect_shift_fail(*w, "wp_b22", rig.nominal_wp_tf, t_corner, "workpiece_on_base_frame");
    }

    // 4. Self-aliasing safety (CODE MAJOR-2): out_corner_world aliases nominal_world (use_count==1) AND out_detail aliases workpiece_frame_id!
    {
        TeachingWorldHandle w_alias;
        ASSERT_TRUE(EnvelopeRig::BuildWorld(rig.base_world_json, w_alias, &det)) << det;
        ASSERT_EQ(w_alias.use_count(), 1L);
        const std::string orig_sha = w_alias->world_sha256;
        std::string fid_and_det = "wp_b22";
        ASSERT_TRUE(BuildShiftedTeachingCornerWorld(*w_alias, fid_and_det, rig.nominal_wp_tf, t_corner, wpol, w_alias, &fid_and_det)) << fid_and_det;
        ASSERT_NE(w_alias, nullptr);
        EXPECT_TRUE(VerifyTeachingWorldDigestIntegrity(*w_alias));
        EXPECT_NE(w_alias->world_sha256, orig_sha);
        EXPECT_TRUE(fid_and_det.empty());
        // Failure aliasing path must fail cleanly without UAF
        auto bad_cor = t_corner; bad_cor[0] = 3.0;
        fid_and_det = "wp_b22";
        EXPECT_FALSE(BuildShiftedTeachingCornerWorld(*w_alias, fid_and_det, rig.nominal_wp_tf, bad_cor, wpol, w_alias, &fid_and_det));
        EXPECT_EQ(w_alias, nullptr);
        EXPECT_EQ(fid_and_det, "non_rigid_corner_workpiece_transform");
    }
}

TEST(TeachingEnvelopeR3Test, UnitD1AMandatoryT1AndRequiredWorldOnVerifyTemplateEnvelopeOffline) {
    EnvelopeRig rig{};
    ASSERT_TRUE(rig.Init()) << rig.init_error;

    // 1. Default EnvelopeVerificationContext MUST have is_t1_mode == true (D1-A) and reject speed > 250 mm/s!
    EnvelopeVerificationContext vctx_def{rig.pkg, rig.tool_snap, rig.q_home, rig.nominal_wp_tf, true, 1.0, 1.0};
    EXPECT_TRUE(vctx_def.is_t1_mode);
    EXPECT_EQ(vctx_def.scene_requirement, SceneRequirement::LEGACY_OPTIONAL);

    const std::string sf_fast = nlohmann::json{
        {"schema_version", "skill-flow/1.0"}, {"program_id", "sf_fast"}, {"module_name", "FAST"},
        {"nodes", {{{"type", "lin"}, {"node_id", "n1"},
            {"target_xyz_rpy_mm_rad", {rig.xyz_home[0] + 10.0, rig.xyz_home[1], rig.xyz_home[2], rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]}},
            {"speed_mm_s", 260.0}}}}}.dump();
    auto m_fast = rig.MakeTemplateManifest(sf_fast);
    EnvelopeVerificationReport rep{};
    EXPECT_EQ(VerifyTemplateEnvelopeOffline(vctx_def, m_fast, rep), TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED);
    EXPECT_EQ(rep.failed_stage, BurstPreflightStage::P2_VELOCITY_AND_T1);
    EXPECT_EQ(rep.diagnostic_code, "T1_SPEED_LIMIT_EXCEEDED");
    EXPECT_FALSE(rep.all_clear);

    // 2. Policy guard rejections on EnvelopeVerificationContext
    auto m_ok = rig.MakeTemplateManifest(rig.lowered.native_skill_flow_json);
    {
        auto bad = vctx_def; bad.scene_requirement = static_cast<SceneRequirement>(99u);
        EXPECT_EQ(VerifyTemplateEnvelopeOffline(bad, m_ok, rep), TemplateGateStatus::INVALID_ARGUMENT);
        EXPECT_EQ(rep.diagnostic_code, "INVALID_SCENE_REQUIREMENT");
    }
    {
        auto bad = vctx_def; bad.scene_requirement = SceneRequirement::LEGACY_OPTIONAL; bad.verified_world = rig.world;
        EXPECT_EQ(VerifyTemplateEnvelopeOffline(bad, m_ok, rep), TemplateGateStatus::INVALID_ARGUMENT);
        EXPECT_EQ(rep.diagnostic_code, "INVALID_SCENE_REQUIREMENT");
    }
    {
        auto bad = vctx_def; bad.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        bad.verified_world = rig.world; bad.world_check = EnvelopeRig::MakeWorldCheck(*rig.world); bad.is_t1_mode = false;
        EXPECT_EQ(VerifyTemplateEnvelopeOffline(bad, m_ok, rep), TemplateGateStatus::INVALID_ARGUMENT);
        EXPECT_EQ(rep.diagnostic_code, "T1_MODE_REQUIRED");
    }
    {
        auto bad = vctx_def; bad.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        bad.verified_world.reset();
        EXPECT_EQ(VerifyTemplateEnvelopeOffline(bad, m_ok, rep), TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED);
        EXPECT_EQ(rep.failed_stage, BurstPreflightStage::WORLD_VALIDATION);
        EXPECT_EQ(rep.diagnostic_code, "WORLD_REQUIRED");
    }
    {
        ValidatedSceneView rogue{}; rogue.valid = true; rogue.ts_ns = kSnapTsNs; rogue.scene_revision = 42ULL;
        auto bad = vctx_def; bad.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
        bad.verified_world = rig.world; bad.world_check = EnvelopeRig::MakeWorldCheck(*rig.world); bad.optional_scene = &rogue;
        EXPECT_EQ(VerifyTemplateEnvelopeOffline(bad, m_ok, rep), TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED);
        EXPECT_EQ(rep.failed_stage, BurstPreflightStage::WORLD_VALIDATION);
        EXPECT_EQ(rep.diagnostic_code, "WORLD_GEOMETRY_MISMATCH");
    }

    // 3. Hardened REQUIRED_VERIFIED_WORLD positive pass (nominal + 64 corners with shifted corner worlds!)
    auto vctx_req = vctx_def;
    vctx_req.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
    vctx_req.verified_world = rig.world;
    vctx_req.world_check = EnvelopeRig::MakeWorldCheck(*rig.world);
    ASSERT_EQ(VerifyTemplateEnvelopeOffline(vctx_req, m_ok, rep), TemplateGateStatus::OK) << rep.diagnostic_code << ":" << rep.detail;
    EXPECT_TRUE(rep.nominal_checked && rep.all_clear && rep.corners_checked == 64u && rep.failed_corner_index == -1);

    // 4. D2-A on VerifyTemplateEnvelopeOffline: shifted workpiece OBB collides ONLY at corner -> P4_COLLISION!
    {
        auto wp_col_j = rig.base_world_json;
        wp_col_j["snapshot"]["obstacles"][0]["center_mm"] = {0.0, -32.0, 0.0};
        wp_col_j["snapshot"]["obstacles"][0]["half_extents_mm"] = {4.0, 4.0, 4.0};
        TeachingWorldHandle w_wp; std::string wdet;
        ASSERT_TRUE(EnvelopeRig::BuildWorld(wp_col_j, w_wp, &wdet)) << wdet;
        auto vc_wp = vctx_req;
        vc_wp.verified_world = w_wp;
        vc_wp.world_check = EnvelopeRig::MakeWorldCheck(*w_wp);
        EnvelopeVerificationReport r_wp{};
        EXPECT_EQ(VerifyTemplateEnvelopeOffline(vc_wp, m_ok, r_wp), TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED);
        EXPECT_TRUE(r_wp.nominal_checked);
        EXPECT_FALSE(r_wp.all_clear);
        EXPECT_GE(r_wp.failed_corner_index, 0);
        EXPECT_EQ(r_wp.failed_stage, BurstPreflightStage::P4_COLLISION);
        EXPECT_EQ(r_wp.diagnostic_code, "COLLISION_REJECTED");
    }
}

TEST(TeachingEnvelopeR3Test, UnitTeachingEnvelopePassMultiSeamDiagnosticAndWorkpieceVsFixedCornerCollisions) {
    EnvelopeRig rig{};
    ASSERT_TRUE(rig.Init()) << rig.init_error;

    // 1. 1-seam full hardened teaching envelope PASS + §4.8.1 preview-diagnostic/1.0 PASS integration!
    TeachingPreviewContextHandle ctx; std::string det;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeContextInput(), ctx, &det), TeachingPreviewStatus::OK) << det;
    TeachingEnvelopeReport trep{};
    BurstPreflightResult pf{};
    ASSERT_EQ(VerifyTeachingEnvelopeOffline(ctx, rig.lowered.burst_ir, &rig.lowered.source_map, trep, &pf), TemplateGateStatus::OK)
        << trep.base.diagnostic_code << ":" << trep.base.detail;
    EXPECT_TRUE(trep.base.nominal_checked);
    EXPECT_EQ(trep.base.corners_checked, 64u);
    EXPECT_EQ(trep.base.failed_corner_index, -1);
    EXPECT_TRUE(trep.base.all_clear);
    EXPECT_EQ(trep.base.failed_stage, BurstPreflightStage::NONE);
    EXPECT_TRUE(trep.has_min_clearance);
    EXPECT_GE(trep.min_clearance_mm, 0.0);
    EXPECT_LT(trep.min_clearance_mm, 1.0e9);
    EXPECT_TRUE(trep.has_max_tcp_speed);
    EXPECT_GT(trep.max_tcp_speed_mm_s, 0.0);
    EXPECT_LE(trep.max_tcp_speed_mm_s, 250.0);
    EXPECT_EQ(trep.nominal_bursts, 3u);
    EXPECT_GT(trep.nominal_samples, 0u);
    ASSERT_EQ(trep.verified_recipe_ids.size(), 1u);
    EXPECT_EQ(trep.verified_recipe_ids[0], "mig_steel");
    EXPECT_EQ(pf.status, BurstPreflightStatus::OK);
    EXPECT_EQ(pf.samples.size(), trep.nominal_samples);
    // Verify strict joint continuity across EVERY consecutive sample including Burst 0 -> Burst 1 -> Burst 2 boundaries!
    {
        const double dt = static_cast<double>(rig.pkg.safety.cycle_ns) * 1.0e-9;
        for (std::size_t k = 1u; k < pf.samples.size(); ++k) {
            for (int j = 0; j < rig.pkg.safety.num_joints; ++j) {
                const auto u = static_cast<std::size_t>(j);
                EXPECT_LE(std::fabs(pf.samples[k].q_rad[u] - pf.samples[k - 1u].q_rad[u]),
                          rig.pkg.safety.qd_max[u] * dt + 1.0e-5) << "sample=" << k << " j=" << j;
            }
        }
    }

    TeachingDiagnosticBuildInput din{};
    din.operation_id = "op_sh07_0001"; din.world_id = ctx->world->world_id; din.world_revision = ctx->world->revision;
    din.draft_sha256 = rig.lowered.draft_sha256; din.preview_hash = kPreviewSha; din.visual_trace_ref = "trace_sh07_01";
    din.source_map = &rig.lowered.source_map;
    din.envelope = {trep.base.nominal_checked, static_cast<uint8_t>(trep.base.corners_checked), trep.base.failed_corner_index, trep.base.all_clear};
    din.immutable_context_pins_match = true; din.audience = DiagnosticAudience::MACHINE_HMI;
    std::string diag_json, diag_err; TeachingDiagnosticSummary dsum{};
    ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(pf, din, diag_json, &dsum, &diag_err)) << diag_err;
    EXPECT_EQ(dsum.result, "PASS");
    EXPECT_EQ(dsum.failed_stage, "NONE");
    EXPECT_EQ(dsum.checks.ik, DiagnosticCheckState::PASS);
    EXPECT_EQ(dsum.checks.reachability, DiagnosticCheckState::PASS);
    EXPECT_EQ(dsum.checks.singularity, DiagnosticCheckState::PASS);
    EXPECT_EQ(dsum.checks.collision, DiagnosticCheckState::PASS);
    EXPECT_EQ(dsum.checks.workspace_zones, DiagnosticCheckState::PASS);
    EXPECT_EQ(dsum.checks.t1_velocity, DiagnosticCheckState::PASS);
    EXPECT_EQ(dsum.checks.submit_io, DiagnosticCheckState::PASS);
    EXPECT_EQ(dsum.checks.shield, DiagnosticCheckState::PASS);
    {
        const auto p_ok = nlohmann::json::parse(diag_json);
        EXPECT_EQ(p_ok["preview_hash"].get<std::string>(), kPreviewSha);
        EXPECT_EQ(p_ok["collision"]["clearance_scope"].get<std::string>(), "FULL_TRAJECTORY");
        EXPECT_EQ(p_ok["envelope"]["corners_checked"].get<int>(), 64);
        EXPECT_TRUE(p_ok["envelope"]["all_clear"].get<bool>());
    }

    // 2. 2-seam multi-burst (5 bursts, 2 ARC_START/ARC_END pairs, 2 distinct recipes) PASS!
    {
        LoweredTeachingProgram two_p{};
        ASSERT_TRUE(rig.LowerTwoSeams(rig.world, two_p, &det)) << det;
        TeachingEnvelopeReport rep2{}; BurstPreflightResult pf2{};
        ASSERT_EQ(VerifyTeachingEnvelopeOffline(ctx, two_p.burst_ir, &two_p.source_map, rep2, &pf2), TemplateGateStatus::OK)
            << rep2.base.diagnostic_code << ":" << rep2.base.detail;
        EXPECT_TRUE(rep2.base.all_clear && rep2.base.corners_checked == 64u);
        EXPECT_EQ(rep2.nominal_bursts, 5u);
        ASSERT_EQ(rep2.verified_recipe_ids.size(), 2u);
        EXPECT_EQ(rep2.verified_recipe_ids[0], "mig_steel");
        EXPECT_EQ(rep2.verified_recipe_ids[1], "mig_steel_alt");
        const double dt = static_cast<double>(rig.pkg.safety.cycle_ns) * 1.0e-9;
        for (std::size_t k = 1u; k < pf2.samples.size(); ++k) {
            for (int j = 0; j < rig.pkg.safety.num_joints; ++j) {
                const auto u = static_cast<std::size_t>(j);
                EXPECT_LE(std::fabs(pf2.samples[k].q_rad[u] - pf2.samples[k - 1u].q_rad[u]),
                          rig.pkg.safety.qd_max[u] * dt + 1.0e-5) << "2seam sample=" << k << " j=" << j;
            }
        }
    }

    // 3. D2-A PROOF #1: Workpiece OBB (obb_part_A on wp_b22) shifts into fixed start_q11 approach corridor at +dy corner!
    // Nominal: obb_part_A at local (0, -32, 0), half_ext=(4,4,4) -> +Y face at home_y - 28mm (28mm > 26mm CLEAR).
    // Corner +dy (+6mm): obb_part_A shifts to base (home_x, home_y - 26, home_z) -> +Y face at home_y - 22mm (< 26mm COLLISION at fixed start_q11!).
    {
        auto wp_col_j = rig.base_world_json;
        wp_col_j["snapshot"]["obstacles"][0]["center_mm"] = {0.0, -32.0, 0.0};
        wp_col_j["snapshot"]["obstacles"][0]["half_extents_mm"] = {4.0, 4.0, 4.0};
        TeachingWorldHandle w_wp; ASSERT_TRUE(EnvelopeRig::BuildWorld(wp_col_j, w_wp, &det)) << det;
        LoweredTeachingProgram lp_wp{}; ASSERT_TRUE(rig.LowerOneSeam(w_wp, lp_wp, &det)) << det;
        TeachingPreviewContextHandle ctx_wp;
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeContextInput(w_wp), ctx_wp, &det), TeachingPreviewStatus::OK) << det;
        TeachingEnvelopeReport r_wp{}; BurstPreflightResult pf_wp{};
        EXPECT_EQ(VerifyTeachingEnvelopeOffline(ctx_wp, lp_wp.burst_ir, &lp_wp.source_map, r_wp, &pf_wp),
                  TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED);
        EXPECT_TRUE(r_wp.base.nominal_checked) << r_wp.base.diagnostic_code << ":" << r_wp.base.detail;
        EXPECT_FALSE(r_wp.base.all_clear);
        EXPECT_GE(r_wp.base.failed_corner_index, 0);
        EXPECT_EQ(r_wp.base.failed_stage, BurstPreflightStage::P4_COLLISION);
        EXPECT_EQ(r_wp.base.diagnostic_code, "COLLISION_REJECTED");
        EXPECT_EQ(pf_wp.evidence.collision.colliding_id, "obb_part_A");
        EXPECT_TRUE(pf_wp.samples.empty());
        EXPECT_FALSE(r_wp.has_min_clearance);

        // Diagnostic builder §4.8.1 negative check on failed corner
        auto din_fail = din; din_fail.draft_sha256 = lp_wp.draft_sha256; din_fail.source_map = &lp_wp.source_map;
        din_fail.envelope = {r_wp.base.nominal_checked, static_cast<uint8_t>(r_wp.base.corners_checked), r_wp.base.failed_corner_index, r_wp.base.all_clear};
        std::string dj, de; TeachingDiagnosticSummary ds{};
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(pf_wp, din_fail, dj, &ds, &de)) << de;
        EXPECT_EQ(ds.result, "REJECTED");
        EXPECT_EQ(ds.failed_stage, "P4_COLLISION");
        EXPECT_EQ(ds.semantic_node_id, "s2");
        const auto parsed = nlohmann::json::parse(dj);
        EXPECT_TRUE(parsed["preview_hash"].is_null());
        EXPECT_EQ(parsed["envelope"]["all_clear"].get<bool>(), false);
        EXPECT_EQ(parsed["envelope"]["failed_corner_index"].get<int>(), r_wp.base.failed_corner_index);
    }

    // 4. D2-A PROOF #2: Fixed clamp OBB (obb_clamp_C on base) stays FIXED and catches shifted seam at +dy corner!
    {
        auto cl_col_j = rig.base_world_json;
        cl_col_j["snapshot"]["obstacles"][2]["center_mm"] = {rig.xyz_home[0] + 18.0, rig.xyz_home[1] + 32.0, rig.xyz_home[2]};
        cl_col_j["snapshot"]["obstacles"][2]["half_extents_mm"] = {4.0, 4.0, 4.0};
        TeachingWorldHandle w_cl; ASSERT_TRUE(EnvelopeRig::BuildWorld(cl_col_j, w_cl, &det)) << det;
        LoweredTeachingProgram lp_cl{}; ASSERT_TRUE(rig.LowerOneSeam(w_cl, lp_cl, &det)) << det;
        TeachingPreviewContextHandle ctx_cl;
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeContextInput(w_cl), ctx_cl, &det), TeachingPreviewStatus::OK) << det;
        TeachingEnvelopeReport r_cl{}; BurstPreflightResult pf_cl{};
        EXPECT_EQ(VerifyTeachingEnvelopeOffline(ctx_cl, lp_cl.burst_ir, &lp_cl.source_map, r_cl, &pf_cl),
                  TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED);
        EXPECT_TRUE(r_cl.base.nominal_checked);
        EXPECT_GE(r_cl.base.failed_corner_index, 0);
        EXPECT_EQ(r_cl.base.failed_stage, BurstPreflightStage::P4_COLLISION);
        EXPECT_EQ(pf_cl.evidence.collision.colliding_id, "obb_clamp_C");
        EXPECT_TRUE(pf_cl.samples.empty());
    }

    // 5. Workspace zone keepout hit ONLY at corner -> P5_WORKSPACE_ZONES + §4.8.1 mid-program diagnostic + sample_cursor offset!
    {
        auto in_z = rig.MakeContextInput();
        in_z.zones.cartesian_count = 1u;
        in_z.zones.cartesian[0].id = 1u;
        in_z.zones.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_STOP;
        in_z.zones.cartesian[0].origin_xyz_mm = {rig.xyz_home[0] + 18.0 + 6.0, rig.xyz_home[1] - 6.0, rig.xyz_home[2] - 4.0};
        in_z.zones.cartesian[0].min_xyz_mm = {-2.5, -2.5, -2.5};
        in_z.zones.cartesian[0].max_xyz_mm = {2.5, 2.5, 2.5};
        TeachingPreviewContextHandle ctx_z;
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(in_z, ctx_z, &det), TeachingPreviewStatus::OK) << det;
        TeachingEnvelopeReport r_z{}; BurstPreflightResult pf_z{};
        EXPECT_EQ(VerifyTeachingEnvelopeOffline(ctx_z, rig.lowered.burst_ir, &rig.lowered.source_map, r_z, &pf_z),
                  TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED);
        EXPECT_TRUE(r_z.base.nominal_checked);
        EXPECT_GE(r_z.base.failed_corner_index, 0);
        EXPECT_EQ(r_z.base.failed_stage, BurstPreflightStage::P5_WORKSPACE_ZONES);
        EXPECT_TRUE(pf_z.samples.empty());
        // Mid-program failure at burst 1 (bi < last_motion_bi=4): MUST NOT claim false FULL_TRAJECTORY!
        EXPECT_EQ(pf_z.evidence.clearance_scope, DiagnosticClearanceScope::NOT_COMPUTED);
        EXPECT_TRUE(pf_z.evidence.has_failed_sample);
        EXPECT_GT(pf_z.evidence.failed_sample_index, 10ULL);
        EXPECT_EQ(pf_z.evidence.zone.violating_step, static_cast<std::size_t>(pf_z.evidence.failed_sample_index));
        auto din_z = din;
        din_z.envelope = {r_z.base.nominal_checked, static_cast<uint8_t>(r_z.base.corners_checked), r_z.base.failed_corner_index, r_z.base.all_clear};
        std::string dj_z, de_z; TeachingDiagnosticSummary ds_z{};
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(pf_z, din_z, dj_z, &ds_z, &de_z)) << de_z;
        EXPECT_EQ(ds_z.result, "REJECTED");
        EXPECT_EQ(ds_z.failed_stage, "P5_WORKSPACE_ZONES");
        EXPECT_EQ(ds_z.checks.workspace_zones, DiagnosticCheckState::FAIL);
        EXPECT_EQ(ds_z.checks.collision, DiagnosticCheckState::NOT_RUN);
        const auto pz = nlohmann::json::parse(dj_z);
        EXPECT_TRUE(pz["preview_hash"].is_null());
        EXPECT_EQ(pz["collision"]["clearance_scope"].get<std::string>(), "NOT_COMPUTED");
    }

    // 5b. Mid-program P6_SAFETY_SHIELD_DRY_RUN corner failure (bi=0 < last_motion_bi=4) -> strips collision & zone PASS!
    {
        auto in_sh = rig.MakeContextInput();
        in_sh.package.safety.workspace_y_max = rig.xyz_home[1] + 2.5;  // Nominal y==xyz_home[1] passes; corner +dy(+6mm) violates CARTESIAN_LIMIT!
        TeachingPreviewContextHandle ctx_sh;
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(in_sh, ctx_sh, &det), TeachingPreviewStatus::OK) << det;
        TeachingEnvelopeReport r_sh{}; BurstPreflightResult pf_sh{};
        EXPECT_EQ(VerifyTeachingEnvelopeOffline(ctx_sh, rig.lowered.burst_ir, &rig.lowered.source_map, r_sh, &pf_sh),
                  TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED);
        EXPECT_TRUE(r_sh.base.nominal_checked) << r_sh.base.diagnostic_code << ":" << r_sh.base.detail;
        EXPECT_GE(r_sh.base.failed_corner_index, 0);
        EXPECT_EQ(r_sh.base.failed_stage, BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN);
        EXPECT_EQ(r_sh.base.diagnostic_code, "SAFETY_SHIELD_REJECTED");
        EXPECT_TRUE(pf_sh.samples.empty());
        auto din_sh = din;
        din_sh.envelope = {r_sh.base.nominal_checked, static_cast<uint8_t>(r_sh.base.corners_checked), r_sh.base.failed_corner_index, r_sh.base.all_clear};
        std::string dj_sh, de_sh; TeachingDiagnosticSummary ds_sh{};
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(pf_sh, din_sh, dj_sh, &ds_sh, &de_sh)) << de_sh;
        EXPECT_EQ(ds_sh.result, "REJECTED");
        EXPECT_EQ(ds_sh.failed_stage, "P6_SAFETY_SHIELD_DRY_RUN");
        EXPECT_EQ(ds_sh.checks.shield, DiagnosticCheckState::FAIL);
        EXPECT_EQ(ds_sh.checks.collision, DiagnosticCheckState::NOT_RUN);
        EXPECT_EQ(ds_sh.checks.workspace_zones, DiagnosticCheckState::NOT_RUN);
        const auto psh = nlohmann::json::parse(dj_sh);
        EXPECT_TRUE(psh["preview_hash"].is_null());
        EXPECT_EQ(psh["collision"]["clearance_scope"].get<std::string>(), "NOT_COMPUTED");
    }

    auto make_ir_around = [&](const std::array<double, 3>& xyz0, const std::array<double, 3>& rpy0, double spd) {
        BurstProgramIr ir = rig.lowered.burst_ir;
        for (auto& blk : ir.blocks) {
            if (blk.kind != IrBlockKind::MOTION_BURST) continue;
            for (auto& seg : blk.motion_segments) {
                seg.target_xyz_rpy_mm_rad[0] = xyz0[0] + (seg.target_xyz_rpy_mm_rad[0] - rig.xyz_home[0]);
                seg.target_xyz_rpy_mm_rad[1] = xyz0[1] + (seg.target_xyz_rpy_mm_rad[1] - rig.xyz_home[1]);
                seg.target_xyz_rpy_mm_rad[2] = xyz0[2] + (seg.target_xyz_rpy_mm_rad[2] - rig.xyz_home[2]);
                seg.target_xyz_rpy_mm_rad[3] = rpy0[0];
                seg.target_xyz_rpy_mm_rad[4] = rpy0[1];
                seg.target_xyz_rpy_mm_rad[5] = rpy0[2];
                seg.speed_mm_s = spd;
            }
        }
        return ir;
    };

    // 6. Deterministic corner P1_IK_AND_WEAVE / CART_IK_UNREACHABLE (j1 hard-stop [-0.05, +0.05] rad at q_home, dy=120mm)
    {
        auto in_ik = rig.MakeContextInput(nullptr, {0.0, 120.0, 0.0, 0.0, 0.0, 0.0});
        in_ik.package.safety.q_min[0] = -0.05; in_ik.package.safety.q_max[0] = 0.05;
        in_ik.package.kinematics.joints[0].dh.q_min = -0.05; in_ik.package.kinematics.joints[0].dh.q_max = 0.05;
        in_ik.package.kinematics.joints[0].min_limit = -0.05; in_ik.package.kinematics.joints[0].max_limit = 0.05;
        TeachingPreviewContextHandle ctx_ik;
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(in_ik, ctx_ik, &det), TeachingPreviewStatus::OK) << det;
        TeachingEnvelopeReport r_ik{}; BurstPreflightResult pf_ik{};
        EXPECT_EQ(VerifyTeachingEnvelopeOffline(ctx_ik, rig.lowered.burst_ir, &rig.lowered.source_map, r_ik, &pf_ik), TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED);
        EXPECT_TRUE(r_ik.base.nominal_checked) << r_ik.base.diagnostic_code << ":" << r_ik.base.detail;
        EXPECT_GE(r_ik.base.failed_corner_index, 0);
        EXPECT_EQ(r_ik.base.failed_stage, BurstPreflightStage::P1_IK_AND_WEAVE) << "c=" << r_ik.base.failed_corner_index << " " << r_ik.base.detail;
        EXPECT_EQ(r_ik.base.diagnostic_code, "CART_IK_UNREACHABLE") << "c=" << r_ik.base.failed_corner_index << " " << r_ik.base.detail;
        EXPECT_TRUE(pf_ik.samples.empty());
    }

    // 6b. Deterministic BRANCH_FLIP_AT_CORNER (5-checkpoint detector catches > 1.8 rad smooth wrist swing around singularity cone)
    {
        auto q_near = rig.q_home;
        q_near[4] = 10.0 * kDegToRad;  // +10 deg wrist pitch: well above sigma_min_threshold=0.001
        std::array<double, 3> xyz_n{}, rpy_n{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose11(rig.pkg, rig.tool_snap, q_near, xyz_n, rpy_n));
        auto w_bf_j = rig.base_world_json;
        w_bf_j["snapshot"]["frames"][0]["transform_parent_to_frame"] = {
            1.0, 0.0, 0.0, xyz_n[0], 0.0, 1.0, 0.0, xyz_n[1], 0.0, 0.0, 1.0, xyz_n[2], 0.0, 0.0, 0.0, 1.0};
        w_bf_j["snapshot"]["obstacles"][0]["center_mm"] = {10.0, 0.0, 260.0};
        TeachingWorldHandle w_bf; ASSERT_TRUE(EnvelopeRig::BuildWorld(w_bf_j, w_bf, &det)) << det;
        auto in_bf = rig.MakeContextInput(w_bf, {0.0, 0.0, 0.0, 5.0, 22.0, 0.0});
        in_bf.start_q11 = q_near;
        in_bf.nominal_T_base_workpiece = {1.0, 0.0, 0.0, xyz_n[0], 0.0, 1.0, 0.0, xyz_n[1], 0.0, 0.0, 1.0, xyz_n[2], 0.0, 0.0, 0.0, 1.0};
        TeachingPreviewContextHandle ctx_bf;
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(in_bf, ctx_bf, &det), TeachingPreviewStatus::OK) << det;
        const auto ir_bf = make_ir_around(xyz_n, rpy_n, 5.0);
        TeachingEnvelopeReport r_bf{}; BurstPreflightResult pf_bf{};
        EXPECT_EQ(VerifyTeachingEnvelopeOffline(ctx_bf, ir_bf, &rig.lowered.source_map, r_bf, &pf_bf), TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED);
        EXPECT_TRUE(r_bf.base.nominal_checked) << r_bf.base.diagnostic_code << ":" << r_bf.base.detail;
        EXPECT_GE(r_bf.base.failed_corner_index, 0);
        EXPECT_EQ(r_bf.base.failed_stage, BurstPreflightStage::P1_IK_AND_WEAVE);
        EXPECT_EQ(r_bf.base.diagnostic_code, "BRANCH_FLIP_AT_CORNER");
        EXPECT_TRUE(pf_bf.samples.empty());
        auto din_bf = din;
        din_bf.envelope = {r_bf.base.nominal_checked, static_cast<uint8_t>(r_bf.base.corners_checked), r_bf.base.failed_corner_index, r_bf.base.all_clear};
        std::string dj_bf, de_bf; TeachingDiagnosticSummary ds_bf{};
        ASSERT_TRUE(BuildTeachingPreviewDiagnosticJson(pf_bf, din_bf, dj_bf, &ds_bf, &de_bf)) << de_bf;
        EXPECT_EQ(ds_bf.result, "REJECTED");
        EXPECT_EQ(ds_bf.failed_stage, "P1_IK_AND_WEAVE");
        EXPECT_TRUE(nlohmann::json::parse(dj_bf)["preview_hash"].is_null());
    }

    // 7. ApplyWorkpiecePoseShiftToIr: NaN reject, gimbal-lock (+pi/2, -pi/2) SO(3) preservation, and CIRC JOINT_RAD aux shift (CODE MAJOR-3)!
    {
        auto bad_ir = rig.lowered.burst_ir;
        bad_ir.blocks[0].motion_segments[0].target_xyz_rpy_mm_rad[2] = std::numeric_limits<double>::quiet_NaN();
        BurstProgramIr out_ir = rig.lowered.burst_ir;
        EXPECT_FALSE(ApplyWorkpiecePoseShiftToIr(bad_ir, rig.pkg, rig.tool_snap, rig.nominal_wp_tf, rig.nominal_wp_tf, out_ir));
        EXPECT_EQ(out_ir.blocks.size(), rig.lowered.burst_ir.blocks.size());

        // Gimbal lock (+pi/2 and -pi/2) exact SE(3) round-trip
        constexpr double kHalfPi = 1.57079632679489661923;
        const auto t_cor = MulSe3(rig.nominal_wp_tf, MakeSe3Deg({12.0, -8.0, 5.0}, {4.0, -3.0, 6.0}));
        std::array<double, 16> inv_nom{}; double nerr = 1.0;
        ASSERT_TRUE(adapters::VerifyRigidTransformAndInverse(rig.nominal_wp_tf, inv_nom, nerr));
        const auto t_shift = MulSe3(t_cor, inv_nom);
        for (double p_pole : {kHalfPi, -kHalfPi}) {
            BurstProgramIr gl_ir{}; IrBlock blk{}; blk.kind = IrBlockKind::MOTION_BURST;
            MotionSegmentIr seg{}; seg.kind = MotionPrimitiveKind::LIN; seg.space = TargetSpaceKind::CARTESIAN_MM_RPY_RAD;
            seg.target_xyz_rpy_mm_rad = {rig.xyz_home[0] + 10.0, rig.xyz_home[1] - 5.0, rig.xyz_home[2] + 3.0, 0.35, p_pole, 0.72};
            blk.motion_segments.push_back(seg); gl_ir.blocks.push_back(blk);
            BurstProgramIr gl_out{};
            ASSERT_TRUE(ApplyWorkpiecePoseShiftToIr(gl_ir, rig.pkg, rig.tool_snap, rig.nominal_wp_tf, t_cor, gl_out));
            const auto& p_sh = gl_out.blocks[0].motion_segments[0].target_xyz_rpy_mm_rad;
            const auto t_exp = MulSe3(t_shift, MakeSe3Deg({seg.target_xyz_rpy_mm_rad[0], seg.target_xyz_rpy_mm_rad[1], seg.target_xyz_rpy_mm_rad[2]},
                                                          {0.35 / kDegToRad, p_pole / kDegToRad, 0.72 / kDegToRad}));
            const auto t_got = MakeSe3Deg({p_sh[0], p_sh[1], p_sh[2]}, {p_sh[3] / kDegToRad, p_sh[4] / kDegToRad, p_sh[5] / kDegToRad});
            for (std::size_t k = 0u; k < 16u; ++k) EXPECT_NEAR(t_got[k], t_exp[k], 1.0e-9) << "pole=" << p_pole << " k=" << k;
        }

        // CIRC with JOINT_RAD inside seam MUST shift BOTH target (via FK) AND aux_xyz_rpy_mm_rad!
        BurstProgramIr circ_ir{}; IrBlock cblk{}; cblk.kind = IrBlockKind::MOTION_BURST;
        MotionSegmentIr cseg{}; cseg.kind = MotionPrimitiveKind::CIRC; cseg.space = TargetSpaceKind::JOINT_RAD;
        cseg.span.flags = kSpanFlagInsideSeam; cseg.target_q_rad = rig.q_home;
        cseg.aux_xyz_rpy_mm_rad = {rig.xyz_home[0] + 10.0, rig.xyz_home[1] + 5.0, rig.xyz_home[2], rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]};
        cblk.motion_segments.push_back(cseg); circ_ir.blocks.push_back(cblk);
        BurstProgramIr circ_out{};
        ASSERT_TRUE(ApplyWorkpiecePoseShiftToIr(circ_ir, rig.pkg, rig.tool_snap, rig.nominal_wp_tf, t_cor, circ_out));
        const auto& out_seg = circ_out.blocks[0].motion_segments[0];
        EXPECT_EQ(out_seg.space, TargetSpaceKind::CARTESIAN_MM_RPY_RAD);
        const auto t_aux_exp = MulSe3(t_shift, MakeSe3Deg({cseg.aux_xyz_rpy_mm_rad[0], cseg.aux_xyz_rpy_mm_rad[1], cseg.aux_xyz_rpy_mm_rad[2]},
                                                          {rig.rpy_home[0] / kDegToRad, rig.rpy_home[1] / kDegToRad, rig.rpy_home[2] / kDegToRad}));
        const auto t_aux_got = MakeSe3Deg({out_seg.aux_xyz_rpy_mm_rad[0], out_seg.aux_xyz_rpy_mm_rad[1], out_seg.aux_xyz_rpy_mm_rad[2]},
                                          {out_seg.aux_xyz_rpy_mm_rad[3] / kDegToRad, out_seg.aux_xyz_rpy_mm_rad[4] / kDegToRad, out_seg.aux_xyz_rpy_mm_rad[5] / kDegToRad});
        for (std::size_t k = 0u; k < 16u; ++k) EXPECT_NEAR(t_aux_got[k], t_aux_exp[k], 1.0e-9) << "circ_aux k=" << k;
    }
}

TEST(TeachingEnvelopeR3Test, UnitRecipeBindingRestrictedIrAndTamperedContextNegativeControls) {
    EnvelopeRig rig{};
    ASSERT_TRUE(rig.Init()) << rig.init_error;
    TeachingPreviewContextHandle ctx; std::string det;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeContextInput(), ctx, &det), TeachingPreviewStatus::OK) << det;

    TeachingEnvelopeReport rep{}; BurstPreflightResult pf{};
    // 1. Null context
    EXPECT_EQ(VerifyTeachingEnvelopeOffline(nullptr, rig.lowered.burst_ir, nullptr, rep, &pf), TemplateGateStatus::INVALID_ARGUMENT);
    EXPECT_EQ(rep.base.diagnostic_code, "INVALID_CONTEXT");
    EXPECT_TRUE(pf.samples.empty());

    // 2. Tampered context: is_t1_mode = false, singularity disabled, world tampered
    {
        auto tc = std::make_shared<TeachingPreviewContext>(*ctx);
        tc->is_t1_mode = false;
        EXPECT_EQ(VerifyTeachingEnvelopeOffline(tc, rig.lowered.burst_ir, nullptr, rep, &pf), TemplateGateStatus::INVALID_ARGUMENT);
        EXPECT_EQ(rep.base.diagnostic_code, "PREVIEW_CONTEXT_INVALID");
        EXPECT_TRUE(pf.samples.empty());
    }
    {
        auto tc = std::make_shared<TeachingPreviewContext>(*ctx);
        tc->package.safety.check_singularity = false;
        EXPECT_EQ(VerifyTeachingEnvelopeOffline(tc, rig.lowered.burst_ir, nullptr, rep, &pf), TemplateGateStatus::INVALID_ARGUMENT);
        EXPECT_EQ(rep.base.diagnostic_code, "PREVIEW_CONTEXT_INVALID");
    }
    {
        auto tc = std::make_shared<TeachingPreviewContext>(*ctx);
        auto tw = std::make_shared<TeachingWorldSnapshot>(*tc->world);
        tw->obstacles[0].center_mm[0] += 5.0;  // tamper in-memory obstacle while keeping hashes
        tc->world = tw;
        EXPECT_EQ(VerifyTeachingEnvelopeOffline(tc, rig.lowered.burst_ir, nullptr, rep, &pf), TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED);
        EXPECT_EQ(rep.base.failed_stage, BurstPreflightStage::WORLD_VALIDATION);
        EXPECT_EQ(rep.base.diagnostic_code, "WORLD_GEOMETRY_MISMATCH");
    }

    // 3. Unapproved recipe, inline recipe, T1 speed > 250, weave, ISR, forbidden block, bad source map
    auto expect_ir_reject = [&](auto mutator, const char* label) {
        BurstProgramIr bad_ir = rig.lowered.burst_ir;
        mutator(bad_ir);
        TeachingEnvelopeReport r{}; BurstPreflightResult p{};
        EXPECT_NE(VerifyTeachingEnvelopeOffline(ctx, bad_ir, &rig.lowered.source_map, r, &p), TemplateGateStatus::OK) << label;
        EXPECT_FALSE(r.base.all_clear) << label;
        EXPECT_TRUE(p.samples.empty()) << label;
    };
    expect_ir_reject([](auto& ir) { ir.blocks[1].weld.recipe_id = "unapproved_rogue"; ir.blocks[3].weld.recipe_id = "unapproved_rogue"; }, "unapproved_recipe");
    expect_ir_reject([](auto& ir) { ir.blocks[1].weld.has_inline_recipe = true; }, "inline_recipe");
    expect_ir_reject([](auto& ir) { ir.blocks[1].weld.recipe_id = "mig_steel_alt"; }, "mismatched_arc_end_recipe");
    expect_ir_reject([](auto& ir) { ir.blocks[0].motion_segments[0].speed_mm_s = 251.0; }, "t1_speed_exceeded");
    expect_ir_reject([](auto& ir) { ir.blocks[2].motion_segments[0].has_weave = true; }, "weave_forbidden");
    expect_ir_reject([](auto& ir) { ir.blocks[2].motion_segments[0].use_rtcp = true; }, "rtcp_forbidden");
    expect_ir_reject([](auto& ir) { ir.isr_subroutines.push_back({}); }, "isr_forbidden");
    expect_ir_reject([](auto& ir) { IrBlock fb{}; fb.kind = IrBlockKind::FLOW_BRANCH; ir.blocks.push_back(fb); }, "flow_branch_forbidden");
    expect_ir_reject([](auto& ir) { ir.blocks[0].motion_segments[0].span.flags = kSpanFlagInsideSeam; }, "spoofed_inside_seam");

    // 4. Recipe bound ONLY to seam on another frame (wp_other), NOT on pins.workpiece_frame_id ("wp_b22") -> REJECT!
    {
        auto w2_j = rig.base_world_json;
        w2_j["snapshot"]["frames"].push_back({
            {"frame_id", "wp_other"}, {"parent_id", "base"},
            {"transform_parent_to_frame", {1.0, 0.0, 0.0, rig.xyz_home[0] + 100.0, 0.0, 1.0, 0.0, rig.xyz_home[1], 0.0, 0.0, 1.0, rig.xyz_home[2], 0.0, 0.0, 0.0, 1.0}}});
        w2_j["snapshot"]["obstacles"].push_back({
            {"obstacle_id", "obb_part_B"}, {"frame_id", "wp_other"}, {"kind", "workpiece"},
            {"center_mm", {0.0, 0.0, 140.0}}, {"half_extents_mm", {15.0, 15.0, 6.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}});
        w2_j["workpieces"].push_back({{"object_id", "part_B"}, {"frame_id", "wp_other"}, {"obstacle_id", "obb_part_B"}});
        // Remove mig_steel_alt from S1/S2 on wp_b22 and bind it ONLY to S_other on wp_other
        w2_j["seams"] = nlohmann::json::array({
            {{"seam_id", "S1"}, {"workpiece_id", "part_A"}, {"frame_id", "wp_b22"},
             {"path_ref", "path_S1_v1"}, {"entry_pose_ref", "S1_entry"}, {"exit_pose_ref", "S1_exit"},
             {"approved_recipe_ids", nlohmann::json::array({"mig_steel"})}},
            {{"seam_id", "S_other"}, {"workpiece_id", "part_B"}, {"frame_id", "wp_other"},
             {"path_ref", "path_S_other"}, {"entry_pose_ref", "S_other_entry"}, {"exit_pose_ref", "S_other_exit"},
             {"approved_recipe_ids", nlohmann::json::array({"mig_steel_alt"})}}
        });
        TeachingWorldHandle w2; ASSERT_TRUE(EnvelopeRig::BuildWorld(w2_j, w2, &det)) << det;
        TeachingApprovedAssetsInput ai2{};
        for (const auto& r : rig.assets->recipes) ai2.recipes.push_back(r.recipe);
        for (const auto& p : rig.assets->poses) ai2.poses.push_back(p);
        for (const auto& pa : rig.assets->paths) ai2.paths.push_back(pa);
        ai2.poses.push_back({"S_other_entry", "wp_other", {5.0, 0.0, 0.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]}, 80.0});
        ai2.poses.push_back({"S_other_exit", "wp_other", {15.0, 0.0, 8.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]}, 80.0});
        ai2.paths.push_back({"path_S_other", "wp_other", {{5.0, 0.0, 0.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]}, {15.0, 0.0, 0.0, rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]}}});
        TeachingApprovedAssetsHandle a2;
        ASSERT_EQ(BuildVerifiedTeachingApprovedAssets(ai2, a2, &rig.pkg.safety, &det), TeachingCatalogStatus::OK) << det;
        auto in2 = rig.MakeContextInput(w2); in2.assets = a2;
        TeachingPreviewContextHandle ctx2;
        ASSERT_EQ(BuildVerifiedTeachingPreviewContext(in2, ctx2, &det), TeachingPreviewStatus::OK) << det;
        BurstProgramIr ir_other = rig.lowered.burst_ir;
        ir_other.blocks[1].weld.recipe_id = "mig_steel_alt";
        ir_other.blocks[3].weld.recipe_id = "mig_steel_alt";
        TeachingEnvelopeReport r2{}; BurstPreflightResult pf2{};
        EXPECT_EQ(VerifyTeachingEnvelopeOffline(ctx2, ir_other, nullptr, r2, &pf2), TemplateGateStatus::INVALID_ARGUMENT);
        EXPECT_EQ(r2.base.diagnostic_code, "UNAPPROVED_WELD_RECIPE");
        EXPECT_EQ(r2.base.detail, "recipe_not_bound_to_workpiece_frame_seam");
        EXPECT_TRUE(pf2.samples.empty());
    }
}

// ============================================================================
// GROUP 2: PROPERTY TESTS (64/64 Corner Rigid/Fixed Invariants + 64-Case Fast-Reject Oracle)
// ============================================================================

TEST(TeachingEnvelopeR3Test, PropertyAll64CornersRigidWorkpieceFixedFixturesAndFastRejectOracle) {
    EnvelopeRig rig{};
    ASSERT_TRUE(rig.Init()) << rig.init_error;

    // Part A: All 64 corners of BuildShiftedTeachingCornerWorld must produce 64 distinct authentic digests,
    // exact <= 1e-12 immobility for fixture/clamp/table, and exact <= 1e-9 rigid SE(3) shift for workpiece OBB!
    const AllowedPoseEnvelope env{8.0, 7.0, 5.0, 2.5, 2.0, 3.5};
    TeachingWorldValidationPolicy wpol{}; wpol.require_sim_phase1 = true; wpol.require_fixture = true; wpol.require_clamp = true;
    wpol.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
    std::array<double, 16> inv_nom{}; double nerr = 1.0;
    ASSERT_TRUE(adapters::VerifyRigidTransformAndInverse(rig.nominal_wp_tf, inv_nom, nerr));
    std::set<std::string> seen_world_hashes;

    for (uint32_t mask = 0u; mask < 64u; ++mask) {
        const auto sgn = [&](uint32_t bit) noexcept { return ((mask & (1u << bit)) != 0u) ? 1.0 : -1.0; };
        const auto t_delta = MakeSe3Deg({sgn(0u) * env.dx_max_mm, sgn(1u) * env.dy_max_mm, sgn(2u) * env.dz_max_mm},
                                        {sgn(3u) * env.droll_max_deg, sgn(4u) * env.dpitch_max_deg, sgn(5u) * env.dyaw_max_deg});
        const auto t_corner = MulSe3(rig.nominal_wp_tf, t_delta);
        const auto t_shift = MulSe3(t_corner, inv_nom);
        TeachingWorldHandle cw; std::string det;
        ASSERT_TRUE(BuildShiftedTeachingCornerWorld(*rig.world, "wp_b22", rig.nominal_wp_tf, t_corner, wpol, cw, &det)) << "mask=" << mask << " " << det;
        ASSERT_TRUE(VerifyTeachingWorldDigestIntegrity(*cw));
        EXPECT_TRUE(seen_world_hashes.insert(cw->world_sha256).second) << "duplicate corner digest mask=" << mask;
        EXPECT_NE(cw->world_sha256, rig.world->world_sha256);
        EXPECT_EQ(cw->captured_ns, rig.world->captured_ns);
        EXPECT_EQ(cw->snapshot_ts_ns, rig.world->snapshot_ts_ns);

        for (std::size_t i = 0u; i < rig.world->obstacles.size(); ++i) {
            const auto& nb = rig.world->collision_view.obstacles_base[i];
            const auto& cb = cw->collision_view.obstacles_base[i];
            if (nb.kind != "workpiece") {
                for (std::size_t k = 0u; k < 3u; ++k) EXPECT_NEAR(cb.center_base_mm[k], nb.center_base_mm[k], 1.0e-12);
                for (std::size_t k = 0u; k < 9u; ++k) EXPECT_NEAR(cb.rot_base_from_local[k], nb.rot_base_from_local[k], 1.0e-12);
            } else {
                for (std::size_t r = 0u; r < 3u; ++r) {
                    const double ec = t_shift[4u * r + 3u] + t_shift[4u * r] * nb.center_base_mm[0] +
                                      t_shift[4u * r + 1u] * nb.center_base_mm[1] + t_shift[4u * r + 2u] * nb.center_base_mm[2];
                    EXPECT_NEAR(cb.center_base_mm[r], ec, 1.0e-9);
                    for (std::size_t c = 0u; c < 3u; ++c) {
                        const double er = t_shift[4u * r] * nb.rot_base_from_local[c] +
                                          t_shift[4u * r + 1u] * nb.rot_base_from_local[3u + c] +
                                          t_shift[4u * r + 2u] * nb.rot_base_from_local[6u + c];
                        EXPECT_NEAR(cb.rot_base_from_local[3u * r + c], er, 1.0e-9);
                    }
                }
            }
        }
    }
    EXPECT_EQ(seen_world_hashes.size(), 64u);

    // Part B: 2^6 = 64 matrix on VerifyTemplateEnvelopeOffline policy guards vs independent boolean oracle
    const std::string sf_fast = nlohmann::json{
        {"schema_version", "skill-flow/1.0"}, {"program_id", "sf_prop"}, {"module_name", "PROP"},
        {"nodes", {{{"type", "lin"}, {"node_id", "n1"},
            {"target_xyz_rpy_mm_rad", {rig.xyz_home[0] + 8.0, rig.xyz_home[1], rig.xyz_home[2], rig.rpy_home[0], rig.rpy_home[1], rig.rpy_home[2]}},
            {"speed_mm_s", 260.0}}}}}.dump();
    const auto m_fast = rig.MakeTemplateManifest(sf_fast, {2.0, 2.0, 2.0, 1.0, 1.0, 1.0});
    const auto m_slow = rig.MakeTemplateManifest(rig.lowered.native_skill_flow_json, {2.0, 2.0, 2.0, 1.0, 1.0, 1.0});
    const auto wchk_ok = EnvelopeRig::MakeWorldCheck(*rig.world);
    for (uint32_t bits = 0u; bits < 64u; ++bits) {
        const bool req_world = (bits & 1u) != 0u;
        const bool has_world = (bits & 2u) != 0u;
        const bool is_t1 = (bits & 4u) != 0u;
        const bool fast_speed = (bits & 8u) != 0u;
        const bool payload_ok = (bits & 16u) != 0u;
        const bool rigid_nom = (bits & 32u) != 0u;

        // Oracle: exact conditions under which VerifyTemplateEnvelopeOffline MUST reject before/at preflight
        const bool expected_ok =
            payload_ok && rigid_nom &&
            (req_world ? (has_world && is_t1 && !fast_speed) : (!has_world && (!is_t1 || !fast_speed)));

        // Execute ALL 64/64 combinations (60 negative + 4 positive) against the independent oracle with zero skips!
        EnvelopeVerificationContext vc{rig.pkg, rig.tool_snap, rig.q_home, rig.nominal_wp_tf, payload_ok, 1.0, 1.0};
        if (!rigid_nom) vc.nominal_T_base_workpiece[0] = 2.0;
        vc.is_t1_mode = is_t1;
        vc.scene_requirement = req_world ? SceneRequirement::REQUIRED_VERIFIED_WORLD : SceneRequirement::LEGACY_OPTIONAL;
        if (has_world) { vc.verified_world = rig.world; vc.world_check = wchk_ok; }
        EnvelopeVerificationReport r{};
        const auto st = VerifyTemplateEnvelopeOffline(vc, fast_speed ? m_fast : m_slow, r);
        EXPECT_EQ(st == TemplateGateStatus::OK, expected_ok) << "bits=" << bits << " code=" << r.diagnostic_code << " det=" << r.detail;
        EXPECT_EQ(r.all_clear, expected_ok) << "bits=" << bits;
    }
}

// ============================================================================
// GROUP 3: FUZZ TESTS (>= 10,000 Deterministic Mutations — 0 Crash, 0 Bypass)
// ============================================================================

TEST(TeachingEnvelopeR3Test, Fuzz10000MutationsCornerWorldAndEnvelopeGuardsZeroCrashZeroBypass) {
    EnvelopeRig rig{};
    ASSERT_TRUE(rig.Init()) << rig.init_error;
    TeachingPreviewContextHandle ctx; std::string det;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeContextInput(), ctx, &det), TeachingPreviewStatus::OK) << det;

    TeachingWorldValidationPolicy wpol{}; wpol.require_sim_phase1 = true; wpol.require_fixture = true; wpol.require_clamp = true;
    wpol.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
    const auto m_ok = rig.MakeTemplateManifest(rig.lowered.native_skill_flow_json);

    // Pre-build a fixture-on-wp world for fast topology fuzzing
    auto bad_topo_j = rig.base_world_json;
    bad_topo_j["snapshot"]["obstacles"][2]["frame_id"] = "wp_b22";
    bad_topo_j["clamps"][0]["frame_id"] = "wp_b22";
    TeachingWorldHandle w_bad_topo;
    ASSERT_TRUE(EnvelopeRig::BuildWorld(bad_topo_j, w_bad_topo, &det)) << det;

    std::mt19937_64 rng(0x5E07A17EULL);
    std::array<std::size_t, 12> hits{};
    constexpr std::size_t kIters = 10000u;

    for (std::size_t it = 0u; it < kIters; ++it) {
        const std::size_t mode = static_cast<std::size_t>(rng() % 12u);
        ++hits[mode];
        if (mode == 0u) {
            auto t_cor = rig.nominal_wp_tf;
            t_cor[static_cast<std::size_t>(rng() % 12u)] = std::numeric_limits<double>::quiet_NaN();
            TeachingWorldHandle out; std::string err;
            EXPECT_FALSE(BuildShiftedTeachingCornerWorld(*rig.world, "wp_b22", rig.nominal_wp_tf, t_cor, wpol, out, &err));
            EXPECT_EQ(out, nullptr);
        } else if (mode == 1u) {
            auto t_cor = rig.nominal_wp_tf;
            t_cor[0] = 1.0 + 0.05 * static_cast<double>(1u + (rng() % 10u));
            TeachingWorldHandle out; std::string err;
            EXPECT_FALSE(BuildShiftedTeachingCornerWorld(*rig.world, "wp_b22", rig.nominal_wp_tf, t_cor, wpol, out, &err));
            EXPECT_EQ(out, nullptr);
        } else if (mode == 2u) {
            static const char* const kBadIds[] = {"", "base", "CON", "NUL", "COM1", "LPT9", "../wp", "wp$bad", "missing_id"};
            const char* id = kBadIds[rng() % 9u];
            TeachingWorldHandle out; std::string err;
            EXPECT_FALSE(BuildShiftedTeachingCornerWorld(*rig.world, id, rig.nominal_wp_tf, rig.nominal_wp_tf, wpol, out, &err));
            EXPECT_EQ(out, nullptr);
        } else if (mode == 3u) {
            auto t_cor = MulSe3(rig.nominal_wp_tf, MakeSe3Deg({1.0, -1.0, 0.5}, {0.5, -0.5, 0.5}));
            TeachingWorldHandle out; std::string err;
            EXPECT_FALSE(BuildShiftedTeachingCornerWorld(*w_bad_topo, "wp_b22", rig.nominal_wp_tf, t_cor, wpol, out, &err));
            EXPECT_EQ(out, nullptr);
        } else if (mode == 4u) {
            auto tc = std::make_shared<TeachingPreviewContext>(*ctx);
            if ((rng() & 1u) == 0u) tc->is_t1_mode = false; else tc->require_verified_world = false;
            TeachingEnvelopeReport rep{}; BurstPreflightResult pf{};
            EXPECT_NE(VerifyTeachingEnvelopeOffline(tc, rig.lowered.burst_ir, nullptr, rep, &pf), TemplateGateStatus::OK);
            EXPECT_TRUE(pf.samples.empty());
        } else if (mode == 5u) {
            auto tc = std::make_shared<TeachingPreviewContext>(*ctx);
            tc->package.safety.check_singularity = false;
            TeachingEnvelopeReport rep{}; BurstPreflightResult pf{};
            EXPECT_NE(VerifyTeachingEnvelopeOffline(tc, rig.lowered.burst_ir, nullptr, rep, &pf), TemplateGateStatus::OK);
            EXPECT_TRUE(pf.samples.empty());
        } else if (mode == 6u) {
            auto ir = rig.lowered.burst_ir;
            ir.blocks[0].motion_segments[0].speed_mm_s = 250.5 + static_cast<double>(rng() % 500u);
            TeachingEnvelopeReport rep{}; BurstPreflightResult pf{};
            EXPECT_NE(VerifyTeachingEnvelopeOffline(ctx, ir, nullptr, rep, &pf), TemplateGateStatus::OK);
            EXPECT_TRUE(pf.samples.empty());
        } else if (mode == 7u) {
            auto ir = rig.lowered.burst_ir;
            ir.blocks[1].weld.recipe_id = "bad_rec_" + std::to_string(rng() % 100u);
            TeachingEnvelopeReport rep{}; BurstPreflightResult pf{};
            EXPECT_NE(VerifyTeachingEnvelopeOffline(ctx, ir, nullptr, rep, &pf), TemplateGateStatus::OK);
            EXPECT_TRUE(pf.samples.empty());
        } else if (mode == 8u) {
            auto ir = rig.lowered.burst_ir;
            ir.blocks[2].motion_segments[0].kind = static_cast<MotionPrimitiveKind>(1u + (rng() % 6u));
            if (ir.blocks[2].motion_segments[0].kind == MotionPrimitiveKind::LIN) ir.blocks[2].motion_segments[0].kind = MotionPrimitiveKind::PTP;
            TeachingEnvelopeReport rep{}; BurstPreflightResult pf{};
            EXPECT_NE(VerifyTeachingEnvelopeOffline(ctx, ir, nullptr, rep, &pf), TemplateGateStatus::OK);
            EXPECT_TRUE(pf.samples.empty());
        } else if (mode == 9u) {
            EnvelopeVerificationContext vc{rig.pkg, rig.tool_snap, rig.q_home, rig.nominal_wp_tf, true, 1.0, 1.0};
            vc.scene_requirement = SceneRequirement::REQUIRED_VERIFIED_WORLD;
            vc.verified_world = rig.world; vc.world_check = EnvelopeRig::MakeWorldCheck(*rig.world);
            vc.is_t1_mode = false;
            EnvelopeVerificationReport r{};
            EXPECT_EQ(VerifyTemplateEnvelopeOffline(vc, m_ok, r), TemplateGateStatus::INVALID_ARGUMENT);
            EXPECT_FALSE(r.all_clear);
        } else if (mode == 10u) {
            EnvelopeVerificationContext vc{rig.pkg, rig.tool_snap, rig.q_home, rig.nominal_wp_tf, true, 1.0, 1.0};
            vc.scene_requirement = static_cast<SceneRequirement>(2u + (rng() % 200u));
            EnvelopeVerificationReport r{};
            EXPECT_EQ(VerifyTemplateEnvelopeOffline(vc, m_ok, r), TemplateGateStatus::INVALID_ARGUMENT);
            EXPECT_FALSE(r.all_clear);
        } else {
            auto t_nom_bad = rig.nominal_wp_tf;
            t_nom_bad[3] += 0.5 + static_cast<double>(rng() % 10u);
            TeachingWorldHandle out; std::string err;
            EXPECT_FALSE(BuildShiftedTeachingCornerWorld(*rig.world, "wp_b22", t_nom_bad, rig.nominal_wp_tf, wpol, out, &err));
            EXPECT_EQ(out, nullptr);
        }
    }
    for (std::size_t m = 0u; m < hits.size(); ++m) EXPECT_GT(hits[m], 500u) << "mode=" << m;
}

// ============================================================================
// GROUP 4: TIMING BENCHMARKS (Full 65-Pose Sweep, Corner World Build, Fast-Reject)
// ============================================================================

TEST(TeachingEnvelopeR3Test, TimingFull65PoseSweepCornerWorldBuildAndFastReject) {
    EnvelopeRig rig{};
    ASSERT_TRUE(rig.Init()) << rig.init_error;
    TeachingPreviewContextHandle ctx; std::string det;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(rig.MakeContextInput(), ctx, &det), TeachingPreviewStatus::OK) << det;

    // 1. Full 65-pose (nominal + 64 corners) hardened teaching envelope sweep wall latency
    TeachingEnvelopeReport trep{}; BurstPreflightResult pf{};
    const auto t0_sweep = std::chrono::steady_clock::now();
    ASSERT_EQ(VerifyTeachingEnvelopeOffline(ctx, rig.lowered.burst_ir, &rig.lowered.source_map, trep, &pf), TemplateGateStatus::OK)
        << trep.base.diagnostic_code << ":" << trep.base.detail;
    const double sweep_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0_sweep).count();
    EXPECT_TRUE(trep.base.all_clear && trep.base.corners_checked == 64u);
    std::cout << "[SH07_TIMING] full_65pose_teaching_envelope_ms=" << sweep_ms << "\n";
    EXPECT_LT(sweep_ms, 5000.0);

    // 2. Single BuildShiftedTeachingCornerWorld latency (n=300 + 20 warmup)
    TeachingWorldValidationPolicy wpol{}; wpol.require_sim_phase1 = true; wpol.require_fixture = true; wpol.require_clamp = true;
    wpol.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
    const auto t_cor = MulSe3(rig.nominal_wp_tf, MakeSe3Deg({6.0, -6.0, 4.0}, {2.0, -2.0, 3.0}));
    for (int i = 0; i < 20; ++i) {
        TeachingWorldHandle cw; ASSERT_TRUE(BuildShiftedTeachingCornerWorld(*rig.world, "wp_b22", rig.nominal_wp_tf, t_cor, wpol, cw, &det));
    }
    std::vector<double> cw_us(300u);
    for (std::size_t i = 0u; i < cw_us.size(); ++i) {
        TeachingWorldHandle cw;
        const auto s0 = std::chrono::steady_clock::now();
        ASSERT_TRUE(BuildShiftedTeachingCornerWorld(*rig.world, "wp_b22", rig.nominal_wp_tf, t_cor, wpol, cw, &det));
        cw_us[i] = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - s0).count();
    }
    std::sort(cw_us.begin(), cw_us.end());
    const double cw_p50 = cw_us[150u], cw_p99 = cw_us[297u];
    std::cout << "[SH07_TIMING] corner_world_build_us p50=" << cw_p50 << " p99=" << cw_p99 << "\n";
    EXPECT_LT(cw_p50, 1500.0);
    EXPECT_LT(cw_p99, 5000.0);

    // 3. Fast-reject guard latency on tampered context (n=3000 + 200 warmup)
    auto tampered_ctx = std::make_shared<TeachingPreviewContext>(*ctx);
    tampered_ctx->is_t1_mode = false;
    for (int i = 0; i < 200; ++i) {
        TeachingEnvelopeReport r{};
        ASSERT_EQ(VerifyTeachingEnvelopeOffline(tampered_ctx, rig.lowered.burst_ir, nullptr, r, nullptr), TemplateGateStatus::INVALID_ARGUMENT);
    }
    std::vector<double> rej_us(3000u);
    for (std::size_t i = 0u; i < rej_us.size(); ++i) {
        TeachingEnvelopeReport r{};
        const auto s0 = std::chrono::steady_clock::now();
        ASSERT_EQ(VerifyTeachingEnvelopeOffline(tampered_ctx, rig.lowered.burst_ir, nullptr, r, nullptr), TemplateGateStatus::INVALID_ARGUMENT);
        rej_us[i] = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - s0).count();
    }
    std::sort(rej_us.begin(), rej_us.end());
    const double rej_p50 = rej_us[1500u], rej_p99 = rej_us[2970u];
    std::cout << "[SH07_TIMING] fast_reject_tampered_ctx_us p50=" << rej_p50 << " p99=" << rej_p99 << "\n";
    EXPECT_LT(rej_p50, 25.0);
    EXPECT_LT(rej_p99, 150.0);
}

}  // namespace
}  // namespace robotcontroller::planning
