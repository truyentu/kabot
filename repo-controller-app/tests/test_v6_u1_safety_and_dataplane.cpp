#include <gtest/gtest.h>
#include "robotcontroller/dataplane/JointStateLogger.hpp"
#include "robotcontroller/dataplane/WeldProcessLogger.hpp"
#include "robotcontroller/exec/BurstFrontendCompilers.hpp"
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/planning/CollisionPreflightChecker.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <nlohmann/json.hpp>
#include <robotcore/config/RobotPackageLoader.hpp>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/trajectory/JointPtp6.hpp>
#include <robotcore/trajectory/JointPtpN.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <thread>
#include <vector>

namespace {
using namespace robotcontroller;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
std::atomic<uint64_t> g_v6u1_id{1ULL};

std::filesystem::path MakeScratch(const char* tag) {
    const auto d = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                   ("v6u1_" + std::string(tag) + "_" + std::to_string(dataplane::DefaultMonotonicNowNs()) + "_" +
                    std::to_string(g_v6u1_id.fetch_add(1ULL)));
    std::filesystem::create_directories(d);
    return d;
}

dataplane::DiskSpaceSample HealthyDiskProbe(const std::filesystem::path&) noexcept {
    return {100ULL * 1024ULL * 1024ULL * 1024ULL, 80ULL * 1024ULL * 1024ULL * 1024ULL, true};
}

nlohmann::json SendZmq(zmq::socket_t& req, const char* ver, const std::string& type, int64_t& ts, nlohmann::json pl = nlohmann::json::object()) {
    ++ts;
    const std::string raw = nlohmann::json{
        {"schema_version", ver}, {"type", type}, {"correlation_id", "v6u1-" + std::to_string(ts)}, {"ts_ms", ts}, {"payload", std::move(pl)}}.dump();
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    const auto ok = req.recv(rep, zmq::recv_flags::none);
    EXPECT_TRUE(ok.has_value());
    return ok.has_value() ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json{};
}

nlohmann::json MakeLinNode(const char* id, double x_mm = 600.0) {
    return {{"type", "lin"}, {"node_id", id}, {"target_xyz_rpy_mm_rad", {x_mm, 0.0, 400.0, 0.0, 0.0, 0.0}}, {"speed_mm_s", 20.0}};
}

TEST(V6U1SafetyAndDataplaneTest, SkillFlowIfElseAndWhileSeamWeaveFailClosed) {
    auto compile = [](const nlohmann::json& nodes, exec::BurstProgramIr& ir, exec::CompileDiagnostic& diag) {
        const nlohmann::json doc{{"schema_version", "skill-flow/1.0"}, {"program_id", "sf_v6u1"}, {"nodes", nodes}};
        return exec::CompileSkillFlowToBurstIr(doc.dump(), ir, &diag);
    };

    // 1. if/else diverges in inside_seam (then opens arc, else does not) -> fail-closed
    {
        exec::BurstProgramIr ir{}; exec::CompileDiagnostic diag{};
        const auto st = compile(nlohmann::json::array({
            {{"type", "if"}, {"node_id", "if_div_seam"}, {"cond", {{"in_pin", 1}, {"expected_val", true}}},
             {"then_nodes", nlohmann::json::array({{{"type", "arc_start"}, {"node_id", "as1"}}, MakeLinNode("l1")})},
             {"else_nodes", nlohmann::json::array({MakeLinNode("l2")})}},
            {{"type", "arc_end"}, {"node_id", "ae1"}}
        }), ir, diag);
        EXPECT_EQ(st, exec::CompileStatus::UNCLOSED_ARC_OR_BLOCK);
        EXPECT_EQ(diag.code, "IF_SEAM_MISMATCH");
        EXPECT_STREQ(diag.span.node_id, "if_div_seam");
        EXPECT_TRUE(ir.blocks.empty());
    }

    // 2. if/else diverges by closing an open seam on only one branch -> fail-closed
    {
        exec::BurstProgramIr ir{}; exec::CompileDiagnostic diag{};
        const auto st = compile(nlohmann::json::array({
            {{"type", "arc_start"}, {"node_id", "as0"}},
            {{"type", "if"}, {"node_id", "if_close_one"}, {"cond", {{"const_val", true}}},
             {"then_nodes", nlohmann::json::array({MakeLinNode("l1"), {{"type", "arc_end"}, {"node_id", "ae1"}}})},
             {"else_nodes", nlohmann::json::array({MakeLinNode("l2")})}},
            {{"type", "arc_end"}, {"node_id", "ae_end"}}
        }), ir, diag);
        EXPECT_EQ(st, exec::CompileStatus::UNCLOSED_ARC_OR_BLOCK);
        EXPECT_EQ(diag.code, "IF_SEAM_MISMATCH");
        EXPECT_TRUE(ir.blocks.empty());
    }

    // 3. if without else opens arc_start -> implicit false path diverges -> fail-closed
    {
        exec::BurstProgramIr ir{}; exec::CompileDiagnostic diag{};
        const auto st = compile(nlohmann::json::array({
            {{"type", "if"}, {"node_id", "if_no_else_arc"}, {"cond", {{"in_pin", 2}}},
             {"then_nodes", nlohmann::json::array({{{"type", "arc_start"}, {"node_id", "as1"}}, MakeLinNode("l1")})}},
            {{"type", "arc_end"}, {"node_id", "ae1"}}
        }), ir, diag);
        EXPECT_EQ(st, exec::CompileStatus::UNCLOSED_ARC_OR_BLOCK);
        EXPECT_EQ(diag.code, "IF_SEAM_MISMATCH");
        EXPECT_TRUE(ir.blocks.empty());
    }

    // 4. if/else diverges in weave_on (then enables weave, else leaves off) -> fail-closed
    {
        exec::BurstProgramIr ir{}; exec::CompileDiagnostic diag{};
        const auto st = compile(nlohmann::json::array({
            {{"type", "if"}, {"node_id", "if_div_wv"}, {"cond", {{"in_pin", 1}}},
             {"then_nodes", nlohmann::json::array({{{"type", "weave_set"}, {"node_id", "w1"}, {"pattern", "TRIANGULAR"}, {"amplitude_mm", 2.5}, {"wavelength_mm", 10.0}}})},
             {"else_nodes", nlohmann::json::array({MakeLinNode("l2")})}}
        }), ir, diag);
        EXPECT_EQ(st, exec::CompileStatus::UNCLOSED_ARC_OR_BLOCK);
        EXPECT_EQ(diag.code, "IF_WEAVE_MISMATCH");
        EXPECT_TRUE(ir.blocks.empty());
    }

    // 5. if/else diverges in weave config (different amplitude/pattern) -> fail-closed
    {
        exec::BurstProgramIr ir{}; exec::CompileDiagnostic diag{};
        const auto st = compile(nlohmann::json::array({
            {{"type", "if"}, {"node_id", "if_div_wcfg"}, {"cond", {{"in_pin", 1}}},
             {"then_nodes", nlohmann::json::array({{{"type", "weave_set"}, {"node_id", "w1"}, {"pattern", "TRIANGULAR"}, {"amplitude_mm", 2.5}, {"wavelength_mm", 10.0}}})},
             {"else_nodes", nlohmann::json::array({{{"type", "weave_set"}, {"node_id", "w2"}, {"pattern", "SINUSOIDAL"}, {"amplitude_mm", 4.0}, {"wavelength_mm", 10.0}}})}}
        }), ir, diag);
        EXPECT_EQ(st, exec::CompileStatus::UNCLOSED_ARC_OR_BLOCK);
        EXPECT_EQ(diag.code, "IF_WEAVE_MISMATCH");
    }

    // 6. if without else alters weave_on -> fail-closed
    {
        exec::BurstProgramIr ir{}; exec::CompileDiagnostic diag{};
        const auto st = compile(nlohmann::json::array({
            {{"type", "if"}, {"node_id", "if_no_else_wv"}, {"cond", {{"in_pin", 1}}},
             {"then_nodes", nlohmann::json::array({{{"type", "weave_set"}, {"node_id", "w1"}, {"pattern", "SINUSOIDAL"}, {"amplitude_mm", 2.0}, {"wavelength_mm", 8.0}}})}}
        }), ir, diag);
        EXPECT_EQ(st, exec::CompileStatus::UNCLOSED_ARC_OR_BLOCK);
        EXPECT_EQ(diag.code, "IF_WEAVE_MISMATCH");
    }

    // 7. while body alters inside_seam or weave_on -> fail-closed
    {
        exec::BurstProgramIr ir{}; exec::CompileDiagnostic diag{};
        const auto st1 = compile(nlohmann::json::array({
            {{"type", "while"}, {"node_id", "wh_seam"}, {"max_loop_iterations", 3}, {"cond", {{"in_pin", 1}}},
             {"body_nodes", nlohmann::json::array({{{"type", "arc_start"}, {"node_id", "as1"}}, MakeLinNode("l1")})}},
            {{"type", "arc_end"}, {"node_id", "ae1"}}
        }), ir, diag);
        EXPECT_EQ(st1, exec::CompileStatus::UNCLOSED_ARC_OR_BLOCK);
        EXPECT_EQ(diag.code, "WHILE_SEAM_MISMATCH");
        EXPECT_STREQ(diag.span.node_id, "wh_seam");

        const auto st2 = compile(nlohmann::json::array({
            {{"type", "while"}, {"node_id", "wh_wv"}, {"max_loop_iterations", 3}, {"cond", {{"in_pin", 1}}},
             {"body_nodes", nlohmann::json::array({{{"type", "weave_set"}, {"node_id", "w1"}, {"pattern", "LINEAR"}, {"amplitude_mm", 1.5}, {"wavelength_mm", 8.0}}})}}
        }), ir, diag);
        EXPECT_EQ(st2, exec::CompileStatus::UNCLOSED_ARC_OR_BLOCK);
        EXPECT_EQ(diag.code, "WHILE_WEAVE_MISMATCH");
    }

    // 8. Non-array else_nodes rejected fail-closed
    {
        exec::BurstProgramIr ir{}; exec::CompileDiagnostic diag{};
        const auto st = compile(nlohmann::json::array({
            {{"type", "if"}, {"node_id", "if_bad_else"}, {"cond", {{"const_val", true}}},
             {"then_nodes", nlohmann::json::array({MakeLinNode("l1")})},
             {"else_nodes", "not_an_array"}}
        }), ir, diag);
        EXPECT_EQ(st, exec::CompileStatus::SYNTAX_ERROR);
        EXPECT_EQ(diag.code, "BAD_IF");
    }

    // 9. Valid symmetric if/else and balanced while STILL compile cleanly
    {
        exec::BurstProgramIr ir{}; exec::CompileDiagnostic diag{};
        const auto st = compile(nlohmann::json::array({
            {{"type", "if"}, {"node_id", "if_balanced"}, {"cond", {{"in_pin", 1}}},
             {"then_nodes", nlohmann::json::array({
                 {{"type", "weave_set"}, {"node_id", "w1"}, {"pattern", "TRIANGULAR"}, {"amplitude_mm", 2.0}, {"wavelength_mm", 10.0}},
                 {{"type", "arc_start"}, {"node_id", "as1"}}, MakeLinNode("l1"), {{"type", "arc_end"}, {"node_id", "ae1"}}
             })},
             {"else_nodes", nlohmann::json::array({MakeLinNode("l2")})}},
            {{"type", "while"}, {"node_id", "wh_balanced"}, {"max_loop_iterations", 2}, {"cond", {{"in_pin", 2}}},
             {"body_nodes", nlohmann::json::array({
                 {{"type", "arc_start"}, {"node_id", "as2"}}, MakeLinNode("l3", 620.0), {{"type", "arc_end"}, {"node_id", "ae2"}}
             })}}
        }), ir, diag);
        EXPECT_EQ(st, exec::CompileStatus::OK) << diag.code << ": " << diag.message;
        EXPECT_FALSE(ir.blocks.empty());
    }

    // 10. Nested if inside while, empty then/else arrays, and weave toggled ON then back OFF in branch -> OK
    {
        exec::BurstProgramIr ir{}; exec::CompileDiagnostic diag{};
        const auto st = compile(nlohmann::json::array({
            {{"type", "while"}, {"node_id", "wh_nested"}, {"max_loop_iterations", 2}, {"cond", {{"in_pin", 1}}},
             {"body_nodes", nlohmann::json::array({
                 {{"type", "if"}, {"node_id", "if_nested"}, {"cond", {{"in_pin", 2}}},
                  {"then_nodes", nlohmann::json::array({
                      {{"type", "weave_set"}, {"node_id", "w_on"}, {"pattern", "TRIANGULAR"}, {"amplitude_mm", 2.0}, {"wavelength_mm", 8.0}},
                      {{"type", "weave_set"}, {"node_id", "w_off"}, {"pattern", "NONE"}, {"amplitude_mm", 0.0}, {"wavelength_mm", 8.0}}
                  })},
                  {"else_nodes", nlohmann::json::array()}}
             })}},
            {{"type", "if"}, {"node_id", "if_empty_both"}, {"cond", {{"const_val", false}}},
             {"then_nodes", nlohmann::json::array()}, {"else_nodes", nlohmann::json::array()}},
            MakeLinNode("l_end")
        }), ir, diag);
        EXPECT_EQ(st, exec::CompileStatus::OK) << diag.code << ": " << diag.message;
    }
}

TEST(V6U1SafetyAndDataplaneTest, CapsuleRadiiYamlConfigValidationAndLegacyFallback) {
    using namespace planning;
    robotcore::config::RobotPackage pkg6{}, pkg9{};
    const auto yaml6_path = std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml";
    const auto yaml9_path = std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "ndof_workcell_6r_track_pos_9dof.yaml";
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(yaml6_path.string(), pkg6).ok);
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(yaml9_path.string(), pkg9).ok);

    // 1. Legacy packages without `collision:` block fall back safely
    CapsuleRadiiConfig leg6{}, leg9{};
    ASSERT_EQ(LoadPackageCapsuleRadiiFromYaml(yaml6_path, 6u, leg6), CollisionVerdict::CLEAR);
    EXPECT_FALSE(leg6.has_explicit_radii);
    EXPECT_EQ(leg6.link_count, 0u);
    EXPECT_DOUBLE_EQ(leg6.torch_radius_mm, 18.0);
    ASSERT_EQ(LoadPackageCapsuleRadiiFromYaml(yaml9_path, 6u, leg9), CollisionVerdict::CLEAR);
    EXPECT_FALSE(leg9.has_explicit_radii);

    // 2. Configured YAML (both inline flow and block sequence) overrides capsule radii on 6R & N-DOF
    const auto dir = MakeScratch("radii_yaml");
    const auto custom_yaml = dir / "pkg_custom_radii.yaml";
    {
        std::ofstream out(custom_yaml, std::ios::binary);
        out << "robot:\n  name: test6r\ncollision:\n"
            << "  capsule_radii_mm: [54.0, 48.0, 44.0, 40.0, 34.0, 30.0]\n"
            << "  track_radius_mm: 52.0\n"
            << "  flange_radius_mm: 30.0\n"
            << "  torch_radius_mm: 42.0\n";
    }
    CapsuleRadiiConfig custom{};
    ASSERT_EQ(LoadPackageCapsuleRadiiFromYaml(custom_yaml, 6u, custom), CollisionVerdict::CLEAR);
    EXPECT_TRUE(custom.has_explicit_radii);
    EXPECT_EQ(custom.link_count, 6u);
    EXPECT_DOUBLE_EQ(custom.link_radii_mm[0], 54.0);
    EXPECT_DOUBLE_EQ(custom.link_radii_mm[5], 30.0);
    EXPECT_DOUBLE_EQ(custom.track_radius_mm, 52.0);
    EXPECT_DOUBLE_EQ(custom.flange_radius_mm, 30.0);
    EXPECT_DOUBLE_EQ(custom.torch_radius_mm, 42.0);

    // Block list YAML also parses identically (including YAML 1.2 same-indent `-` list & UTF-8 BOM + CRLF + comments)
    CapsuleRadiiConfig blk_cfg{};
    ASSERT_EQ(ParsePackageCapsuleRadiiYaml(
        "\xEF\xBB\xBF" "collision: # inline comment\r\n  capsule_radii_mm:\r\n  - 60\r\n  - 55\r\n  - 50\r\n  - 45\r\n  - 40\r\n  - 35\r\n  torch_radius_mm: 48.0 # comment\r\n",
        6u, blk_cfg), CollisionVerdict::CLEAR);
    EXPECT_TRUE(blk_cfg.has_explicit_radii);
    EXPECT_DOUBLE_EQ(blk_cfg.link_radii_mm[0], 60.0);
    EXPECT_DOUBLE_EQ(blk_cfg.torch_radius_mm, 48.0);

    // Verify larger configured torch radius catches an OBB that legacy 18 mm radius missed (both 6R & 9-DOF)
    const jobs::ToolFrameSnapshot tool6{"welding_torch", "base", pkg6.safety.tcp_xyz_mm, pkg6.safety.tcp_rpy_rad};
    const std::array<double, 6> q6_home{0.0, 0.35, 0.15, 0.0, 0.45, 0.0};
    robotcore::kinematics::FkTransform fk6{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg6.kinematics, q6_home, tool6.tcp_xyz_mm, tool6.tcp_rpy_rad, fk6));
    ValidatedSceneView sc6{1000ULL, 1ULL, {{"near_torch", "fixture", {fk6[3], fk6[7] + 40.0, fk6[11]}, {5.0, 5.0, 5.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}}}, true};
    CollisionCheckConfig cfg_leg{};
    EXPECT_EQ(CheckPoseCollisionFree(pkg6, tool6, q6_home, sc6, 1500ULL, cfg_leg, false).verdict, CollisionVerdict::CLEAR);
    CollisionCheckConfig cfg_custom = cfg_leg;
    cfg_custom.capsule_radii = custom;
    EXPECT_EQ(CheckPoseCollisionFree(pkg6, tool6, q6_home, sc6, 1500ULL, cfg_custom, false).verdict, CollisionVerdict::OBB_COLLISION);

    // Same check for 9-DOF N-DOF cell (also confirms link_radii_mm & track_radius_mm applied)
    const jobs::ToolFrameSnapshot tool9{"welding_torch", "base", pkg9.safety.tcp_xyz_mm, pkg9.safety.tcp_rpy_rad};
    const auto q9_home = BuildPackageHomeJoints11(pkg9);
    std::array<NdofCapsule3D, 16> caps9{}; std::size_t n9 = 0;
    ASSERT_TRUE(BuildNdofCapsules11(pkg9, tool9, q9_home, caps9, n9, &custom));
    ASSERT_GE(n9, 2u);
    EXPECT_DOUBLE_EQ(caps9[n9 - 1u].radius_mm, 42.0);
    const auto p_tcp9 = caps9[n9 - 1u].p1;
    ValidatedSceneView sc9{1000ULL, 1ULL, {{"near_torch9", "fixture", {p_tcp9[0], p_tcp9[1] + 40.0, p_tcp9[2]}, {5.0, 5.0, 5.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}}}, true};
    EXPECT_EQ(CheckPoseCollisionFree11(pkg9, tool9, q9_home, sc9, 1500ULL, cfg_leg, false).verdict, CollisionVerdict::CLEAR);
    EXPECT_EQ(CheckPoseCollisionFree11(pkg9, tool9, q9_home, sc9, 1500ULL, cfg_custom, false).verdict, CollisionVerdict::OBB_COLLISION);

    // 3. Fail-closed validation: <= 0, NaN, Inf, > 1000, wrong count, unknown key, empty collision block
    CapsuleRadiiConfig dummy{};
    EXPECT_EQ(ParsePackageCapsuleRadiiYaml("collision:\n  capsule_radii_mm: [50, 45, 0, 38, 32, 28]\n", 6u, dummy), CollisionVerdict::INVALID_INPUT);
    EXPECT_EQ(ParsePackageCapsuleRadiiYaml("collision:\n  capsule_radii_mm: [50, -5, 40, 38, 32, 28]\n", 6u, dummy), CollisionVerdict::INVALID_INPUT);
    EXPECT_EQ(ParsePackageCapsuleRadiiYaml("collision:\n  capsule_radii_mm: [50, .nan, 40, 38, 32, 28]\n", 6u, dummy), CollisionVerdict::INVALID_INPUT);
    EXPECT_EQ(ParsePackageCapsuleRadiiYaml("collision:\n  capsule_radii_mm: [50, inf, 40, 38, 32, 28]\n", 6u, dummy), CollisionVerdict::INVALID_INPUT);
    EXPECT_EQ(ParsePackageCapsuleRadiiYaml("collision:\n  capsule_radii_mm: [50, 45, 40, 38, 32]\n", 6u, dummy), CollisionVerdict::INVALID_INPUT);
    EXPECT_EQ(ParsePackageCapsuleRadiiYaml("collision:\n  torch_radius_mm: 0.0\n", 6u, dummy), CollisionVerdict::INVALID_INPUT);
    EXPECT_EQ(ParsePackageCapsuleRadiiYaml("collision:\n  unknown_key_mm: 20.0\n", 6u, dummy), CollisionVerdict::INVALID_INPUT);
    EXPECT_EQ(ParsePackageCapsuleRadiiYaml("collision:\n  torch_radius_mm: 1001.0\n", 6u, dummy), CollisionVerdict::INVALID_INPUT);
    EXPECT_EQ(ParsePackageCapsuleRadiiYaml("collision:\n  torch_radius_mm: 20.0\n  torch_radius_mm: 22.0\n", 6u, dummy), CollisionVerdict::INVALID_INPUT);
    EXPECT_EQ(ParsePackageCapsuleRadiiYaml("collision:\n  capsule_radii_mm: [50, 45, 40, 38, 32, 28,]\n", 6u, dummy), CollisionVerdict::INVALID_INPUT);
    EXPECT_EQ(ParsePackageCapsuleRadiiYaml("\tcollision:\n  torch_radius_mm: 25.0\n", 6u, dummy), CollisionVerdict::INVALID_INPUT);
    EXPECT_EQ(ParsePackageCapsuleRadiiYaml("collision:\n\nrobot:\n  name: x\n", 6u, dummy), CollisionVerdict::INVALID_INPUT);
    EXPECT_EQ(LoadPackageCapsuleRadiiFromYaml(dir / "does_not_exist.yaml", 6u, dummy), CollisionVerdict::INVALID_INPUT);

    CollisionCheckConfig bad_zero = cfg_custom; bad_zero.capsule_radii.link_radii_mm[2] = 0.0;
    EXPECT_EQ(CheckPoseCollisionFree(pkg6, tool6, q6_home, sc6, 1500ULL, bad_zero, false).verdict, CollisionVerdict::INVALID_INPUT);
    EXPECT_EQ(CheckPoseCollisionFree11(pkg9, tool9, q9_home, sc9, 1500ULL, bad_zero, false).verdict, CollisionVerdict::INVALID_INPUT);
    EXPECT_FALSE(BuildNdofCapsules11(pkg9, tool9, q9_home, caps9, n9, &bad_zero.capsule_radii));

    CollisionCheckConfig bad_nan = cfg_leg; bad_nan.capsule_radii.torch_radius_mm = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(CheckPoseCollisionFree(pkg6, tool6, q6_home, sc6, 1500ULL, bad_nan, false).verdict, CollisionVerdict::INVALID_INPUT);
    EXPECT_EQ(CheckPoseCollisionFree11(pkg9, tool9, q9_home, sc9, 1500ULL, bad_nan, false).verdict, CollisionVerdict::INVALID_INPUT);

    CollisionCheckConfig bad_step = cfg_leg; bad_step.max_tcp_substep_mm = 0.0;
    EXPECT_EQ(CheckPoseCollisionFree(pkg6, tool6, q6_home, sc6, 1500ULL, bad_step, false).verdict, CollisionVerdict::INVALID_INPUT);
}

TEST(V6U1SafetyAndDataplaneTest, SweptStepGuardCatchesThinObstacleTunneling6RAndNdof) {
    using namespace planning;
    robotcore::config::RobotPackage pkg6{}, pkg9{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/robot_package_e2_valid.yaml", pkg6).ok);
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/ndof_workcell_6r_track_pos_9dof.yaml", pkg9).ok);

    // 1. 6R CheckPlansCollisionFree: thin obstacle at t = 0.25*T with substeps_per_segment = 2
    jobs::SimulatedFeedbackPort fb6{}; jobs::MotionSimRunner r6(fb6);
    ASSERT_EQ(r6.LoadRobotPackageFromFile(std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/robot_package_e2_valid.yaml"), jobs::MotionStatus::OK);
    const jobs::ToolFrameSnapshot tool6{"welding_torch", "base", pkg6.safety.tcp_xyz_mm, pkg6.safety.tcp_rpy_rad};
    const std::array<double, 6> q_a{-0.35, 0.35, 0.15, 0.0, 0.45, 0.0}, q_b{0.35, 0.35, 0.15, 0.0, 0.45, 0.0};
    robotcore::trajectory::JointPtp6Plan plan6{};
    ASSERT_EQ(robotcore::trajectory::PlanJointPtp6(r6.AutoLimits(), {q_a, q_b, 0.5}, plan6), robotcore::trajectory::Ptp6PlanStatus::OK);
    robotcore::trajectory::JointPtp6Sample s25{}, s50{};
    ASSERT_EQ(robotcore::trajectory::SampleJointPtp6(plan6, 0.25 * plan6.total_duration, s25), robotcore::trajectory::SampleStatus::OK);
    ASSERT_EQ(robotcore::trajectory::SampleJointPtp6(plan6, 0.50 * plan6.total_duration, s50), robotcore::trajectory::SampleStatus::OK);
    robotcore::kinematics::FkTransform fk25{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg6.kinematics, s25.q, tool6.tcp_xyz_mm, tool6.tcp_rpy_rad, fk25));

    ValidatedSceneView thin_sc6{1000ULL, 1ULL, {{"thin_bar", "fixture", {fk25[3], fk25[7], fk25[11]}, {4.0, 4.0, 4.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}}}, true};
    CollisionCheckConfig coarse_cfg{}; coarse_cfg.substeps_per_segment = 2u; coarse_cfg.max_tcp_substep_mm = 20.0;
    // Coarse base poses (t=0, 0.5, 1.0) are all CLEAR; swept adaptive guard MUST still catch thin_bar!
    ASSERT_EQ(CheckPoseCollisionFree(pkg6, tool6, q_a, thin_sc6, 1500ULL, coarse_cfg, false).verdict, CollisionVerdict::CLEAR);
    ASSERT_EQ(CheckPoseCollisionFree(pkg6, tool6, s50.q, thin_sc6, 1500ULL, coarse_cfg, false).verdict, CollisionVerdict::CLEAR);
    ASSERT_EQ(CheckPoseCollisionFree(pkg6, tool6, q_b, thin_sc6, 1500ULL, coarse_cfg, false).verdict, CollisionVerdict::CLEAR);
    const auto rep6 = CheckPlansCollisionFree(pkg6, tool6, {plan6}, {false}, thin_sc6, 1500ULL, coarse_cfg);
    EXPECT_EQ(rep6.verdict, CollisionVerdict::OBB_COLLISION);
    EXPECT_EQ(rep6.colliding_id, "thin_bar");

    // 2. N-DOF CheckPlansCollisionFreeN: same anti-tunneling guard on 9-DOF cell
    jobs::SimulatedFeedbackPort fb9{}; jobs::MotionSimRunner r9(fb9);
    ASSERT_EQ(r9.LoadRobotPackageFromFile(std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/ndof_workcell_6r_track_pos_9dof.yaml"), jobs::MotionStatus::OK);
    const jobs::ToolFrameSnapshot tool9{"welding_torch", "base", pkg9.safety.tcp_xyz_mm, pkg9.safety.tcp_rpy_rad};
    auto q9_a = BuildPackageHomeJoints11(pkg9), q9_b = q9_a;
    q9_a[6] = 0.0; q9_b[6] = 0.40;  // 400 mm prismatic rail travel
    robotcore::trajectory::JointPtpNPlan plan9{};
    ASSERT_EQ(robotcore::trajectory::PlanJointPtpN(r9.AutoLimitsN(), {q9_a, q9_b, 0.5, pkg9.safety.num_joints, {}}, plan9), robotcore::trajectory::PtpNPlanStatus::OK);
    robotcore::trajectory::JointPtpNSample s9_25{}, s9_50{};
    ASSERT_EQ(robotcore::trajectory::SampleJointPtpN(plan9, 0.25 * plan9.total_duration, s9_25), robotcore::trajectory::SampleStatus::OK);
    ASSERT_EQ(robotcore::trajectory::SampleJointPtpN(plan9, 0.50 * plan9.total_duration, s9_50), robotcore::trajectory::SampleStatus::OK);
    std::array<NdofCapsule3D, 16> c9_25{}; std::size_t n9_25 = 0;
    ASSERT_TRUE(BuildNdofCapsules11(pkg9, tool9, s9_25.q, c9_25, n9_25));
    const auto tcp9_25 = c9_25[n9_25 - 1u].p1;
    ValidatedSceneView thin_sc9{1000ULL, 1ULL, {{"thin_rail_bar", "fixture", tcp9_25, {4.0, 4.0, 4.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}}}, true};
    ASSERT_EQ(CheckPoseCollisionFree11(pkg9, tool9, q9_a, thin_sc9, 1500ULL, coarse_cfg, false).verdict, CollisionVerdict::CLEAR);
    ASSERT_EQ(CheckPoseCollisionFree11(pkg9, tool9, s9_50.q, thin_sc9, 1500ULL, coarse_cfg, false).verdict, CollisionVerdict::CLEAR);
    ASSERT_EQ(CheckPoseCollisionFree11(pkg9, tool9, q9_b, thin_sc9, 1500ULL, coarse_cfg, false).verdict, CollisionVerdict::CLEAR);
    const auto rep9 = CheckPlansCollisionFreeN(pkg9, tool9, {plan9}, {false}, thin_sc9, 1500ULL, coarse_cfg);
    EXPECT_EQ(rep9.verdict, CollisionVerdict::OBB_COLLISION);
    EXPECT_EQ(rep9.colliding_id, "thin_rail_bar");

    // 2b. MAJOR-1 regression: 9-DOF rail crossing q_track = 0 (0.25 m -> -0.10 m) MUST be CLEAR in empty space and catch obstacle at q_track = 0
    auto q9_pos = BuildPackageHomeJoints11(pkg9), q9_neg = q9_pos, q9_zero = q9_pos;
    q9_pos[6] = 0.25; q9_zero[6] = 0.0; q9_neg[6] = -0.10;
    robotcore::trajectory::JointPtpNPlan plan9_cross{};
    ASSERT_EQ(robotcore::trajectory::PlanJointPtpN(r9.AutoLimitsN(), {q9_pos, q9_neg, 0.5, pkg9.safety.num_joints, {}}, plan9_cross), robotcore::trajectory::PtpNPlanStatus::OK);
    ValidatedSceneView empty_sc{1000ULL, 1ULL, {}, true};
    EXPECT_EQ(CheckPlansCollisionFreeN(pkg9, tool9, {plan9_cross}, {false}, empty_sc, 1500ULL, coarse_cfg).verdict, CollisionVerdict::CLEAR);
    std::array<NdofCapsule3D, 16> c9_z{}; std::size_t n9_z = 0;
    ASSERT_TRUE(BuildNdofCapsules11(pkg9, tool9, q9_zero, c9_z, n9_z));
    ValidatedSceneView zero_obs{1000ULL, 1ULL, {{"rail_zero_bar", "fixture", c9_z[n9_z - 1u].p1, {4.0, 4.0, 4.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}}}, true};
    const auto rep9z = CheckPlansCollisionFreeN(pkg9, tool9, {plan9_cross}, {false}, zero_obs, 1500ULL, coarse_cfg);
    EXPECT_EQ(rep9z.verdict, CollisionVerdict::OBB_COLLISION);
    EXPECT_EQ(rep9z.colliding_id, "rail_zero_bar");

    // 3. Discrete trajectory: adjacent teleport jump > max_tcp_substep_mm rejected fail-closed
    jobs::DiscreteStepTrajectory jump_tr{};
    jump_tr.start_q = q_a; jump_tr.q_steps = {q_b}; jump_tr.qd_steps = {{}}; jump_tr.cycle_ns = pkg6.safety.cycle_ns; jump_tr.valid = true;
    const auto jrep = CheckStepTrajectoryCollisionFree(pkg6, tool6, {jump_tr}, {false}, empty_sc, 1500ULL, coarse_cfg);
    EXPECT_EQ(jrep.verdict, CollisionVerdict::INVALID_INPUT);
    EXPECT_EQ(jrep.colliding_id, "swept_step_exceeded");
}

TEST(V6U1SafetyAndDataplaneTest, WeldProcessLoggerPersistentStreamAndBurstDaemonD3) {
    // 1. WeldProcessLogger persistent stream unit test: 500 writes + live read + Close() frees handle for rename
    {
        const auto dir = MakeScratch("d3_stream");
        dataplane::WeldProcessLogger d3(dir);
        for (uint32_t i = 1u; i <= 500u; ++i) {
            dataplane::WeldProcessRecord r{};
            r.ts_ns = 1000000ULL + static_cast<uint64_t>(i) * 1000000ULL;
            r.seq = i; r.state = welding::WeldState::ARC_ACTIVE; r.arc_on = true; r.gas_valve_on = true;
            r.requested_wire_feed_mm_min = 5500.0; r.measured_wire_feed_mm_min = 5480.0;
            r.requested_voltage_v = 20.0; r.measured_voltage_v = 19.9;
            r.requested_current_a = 165.0; r.measured_current_a = 164.0;
            r.requested_travel_speed_mm_s = 20.0;
            ASSERT_EQ(d3.AppendRecord(r, 1000000ULL), dataplane::LogStatus::OK);
        }
        std::vector<dataplane::WeldProcessRecord> live_read;
        ASSERT_EQ(dataplane::WeldProcessLogger::ReadRecordsJsonl(d3.JsonlPath(), live_read), dataplane::LogStatus::OK);
        EXPECT_EQ(live_read.size(), 500u);
        ASSERT_EQ(d3.WriteSessionReport("sess_d3_stream", "r1", "j1", "h1"), dataplane::LogStatus::OK);
        d3.Close();
        std::error_code ec;
        std::filesystem::rename(d3.JsonlPath(), dir / "weld_process_archived.jsonl", ec);
        EXPECT_FALSE(ec) << ec.message();
    }

    // 2. Live ControllerDaemonHost E2E Burst welding emits monotonic D3 synced < 1 ms with D1
    const auto base = MakeScratch("daemon_burst_d3");
    for (const char* sub : {"jobs", "tools", "data"}) std::filesystem::create_directories(base / sub);
    ipc::ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR;
    cfg.jobs_dir = base / "jobs";
    cfg.tools_dir = base / "tools";
    cfg.data_root = base / "data";
    cfg.session_id = "sess_v6u1_burst_d3";
    cfg.operator_id = "op_v6u1";
    cfg.initial_model_id = "robot_package_e2_valid";
    cfg.cycle_sleep_us = 250u;
    cfg.d1_decimation_stride = 1u;
    cfg.disk_probe_fn = HealthyDiskProbe;

    ipc::ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), ipc::DaemonStatus::OK);
    zmq::context_t zctx(1);
    zmq::socket_t req(zctx, zmq::socket_type::req);
    req.set(zmq::sockopt::rcvtimeo, 3000);
    req.set(zmq::sockopt::sndtimeo, 3000);
    req.connect(host.BoundRepEndpoint());
    int64_t ts = 10;

    ASSERT_EQ(SendZmq(req, "ipc/1.0", "START_HOMING", ts)["type"], "HOMING_STATE");
    for (int i = 0; i < 200; ++i) {
        const auto st = SendZmq(req, "ipc/1.1", "GET_STATUS", ts);
        if (st["payload"].value("runner_state", "") == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    // Register recipe in Nabot catalog so Burst ArcStart("mig_v6u1") resolves valid recipe
    ASSERT_EQ(SendZmq(req, "ipc/1.1", "WELD_RECIPE_CATALOG_UPSERT", ts, {
        {"slot", 1}, {"recipe_id", "mig_v6u1"}, {"wire_feed_mm_min", 5500.0},
        {"voltage_v", 20.5}, {"current_a", 170.0}, {"travel_speed_mm_s", 18.0}
    })["type"], "WELD_RECIPE_UPSERTED");

    // Compute reachable target near home for clean Burst seam (confirm BCO in T1, then run live weld in AUTO)
    robotcore::config::RobotPackage pkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/robot_package_e2_valid.yaml", pkg).ok);
    const jobs::ToolFrameSnapshot tool{"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    auto q_t = planning::BuildPackageHomeJoints11(pkg);
    q_t[0] += 0.06; q_t[1] -= 0.03;
    std::array<double, 3> xyz{}, rpy{};
    ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(pkg, tool, q_t, xyz, rpy));
    char krl_src[512]{};
    std::snprintf(krl_src, sizeof(krl_src),
                  "DEF V6U1_WELD()\n  ArcStart(\"mig_v6u1\")\n  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n  ArcEnd()\nEND\n",
                  xyz[0], xyz[1], xyz[2], rpy[2] / kDegToRad, rpy[1] / kDegToRad, rpy[0] / kDegToRad);
    const auto bco_rep = SendZmq(req, "ipc/1.1", "SELECT_PROGRAM_BCO", ts, {{"program_id", "v6u1_burst_seam"}, {"src_source", krl_src}, {"bco_confirmed", true}});
    ASSERT_EQ(bco_rep["type"], "PROGRAM_BCO_SELECTED") << bco_rep.dump();
    ASSERT_EQ(SendZmq(req, "ipc/1.0", "SET_OPERATION_MODE", ts, {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    const auto start_rep = SendZmq(req, "ipc/1.1", "START_JOB", ts, {{"allow_t1_dry_run", false}});
    ASSERT_EQ(start_rep["type"], "JOB_STARTED") << start_rep.dump();

    bool completed = false;
    for (int i = 0; i < 600; ++i) {
        const auto st = SendZmq(req, "ipc/1.1", "GET_STATUS", ts);
        const std::string os = st["payload"].value("orchestrator_state", "");
        if (os == "COMPLETED" && !st["payload"].value("postflow_gas_active", false)) { completed = true; break; }
        ASSERT_NE(os, "FAULTED") << st.dump();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_TRUE(completed);
    req.close();
    ASSERT_EQ(host.Stop(), ipc::DaemonStatus::OK);

    const auto sdir = cfg.data_root / "sessions" / cfg.session_id;
    std::vector<dataplane::WeldProcessRecord> d3_recs;
    std::vector<dataplane::JointStateRecord> d1_recs;
    ASSERT_EQ(dataplane::WeldProcessLogger::ReadRecordsJsonl(sdir / "weld_process.jsonl", d3_recs), dataplane::LogStatus::OK);
    ASSERT_EQ(dataplane::JointStateLogger::ReadSessionRecordsJsonl(sdir, d1_recs), dataplane::LogStatus::OK);
    ASSERT_GE(d3_recs.size(), 2u);
    ASSERT_FALSE(d1_recs.empty());
    bool saw_arc_on = false;
    for (std::size_t i = 0; i < d3_recs.size(); ++i) {
        if (i > 0u) EXPECT_GE(d3_recs[i].ts_ns, d3_recs[i - 1u].ts_ns);
        EXPECT_FALSE(d3_recs[i].state == welding::WeldState::IDLE && d3_recs[i].arc_on);
        if (d3_recs[i].arc_on && !d3_recs[i].dry_run) EXPECT_GT(d3_recs[i].requested_current_a, 0.0);
        if (d3_recs[i].arc_on && d3_recs[i].state == welding::WeldState::ARC_ACTIVE && !d3_recs[i].dry_run) saw_arc_on = true;
        uint64_t best_skew = std::numeric_limits<uint64_t>::max();
        for (const auto& j : d1_recs) {
            const uint64_t diff = (j.ts_ns >= d3_recs[i].ts_ns) ? (j.ts_ns - d3_recs[i].ts_ns) : (d3_recs[i].ts_ns - j.ts_ns);
            best_skew = std::min(best_skew, diff);
        }
        EXPECT_LT(best_skew, 1000000ULL);  // D1 <-> D3 clock skew < 1 ms
    }
    EXPECT_TRUE(saw_arc_on);
    EXPECT_EQ(d3_recs.back().state, welding::WeldState::IDLE);

    std::ifstream rep_in(sdir / "weld_session_report.json", std::ios::binary);
    ASSERT_TRUE(rep_in.is_open());
    const auto rep_j = nlohmann::json::parse(rep_in);
    EXPECT_EQ(rep_j.value("records_logged", 0ULL), static_cast<uint64_t>(d3_recs.size()));
    EXPECT_GE(rep_j.value("arc_on_cycles", 0ULL), 1ULL);
    EXPECT_GT(rep_j.value("arc_on_time_s", 0.0), 0.0);
    EXPECT_GT(rep_j.value("estimated_weld_length_m", 0.0), 0.0);
    EXPECT_EQ(rep_j.value("job_id", ""), "v6u1_burst_seam");

    // 3. MAJOR-2 regression: STOP_JOB mid-seam in PollOnce() MUST emit closing IDLE (arc_on=false) D3 record; non-weld Burst emits 0 D3
    {
        const auto base2 = MakeScratch("daemon_burst_stop");
        for (const char* sub : {"jobs", "tools", "data"}) std::filesystem::create_directories(base2 / sub);
        ipc::ControllerDaemonConfig cfg2 = cfg;
        cfg2.jobs_dir = base2 / "jobs"; cfg2.tools_dir = base2 / "tools"; cfg2.data_root = base2 / "data";
        cfg2.session_id = "sess_v6u1_burst_stop";
        ipc::ControllerDaemonHost host2(cfg2);
        ASSERT_EQ(host2.StartAsync(), ipc::DaemonStatus::OK);
        zmq::socket_t req2(zctx, zmq::socket_type::req);
        req2.set(zmq::sockopt::rcvtimeo, 3000); req2.set(zmq::sockopt::sndtimeo, 3000);
        req2.connect(host2.BoundRepEndpoint());
        int64_t ts2 = 100;
        ASSERT_EQ(SendZmq(req2, "ipc/1.0", "START_HOMING", ts2)["type"], "HOMING_STATE");
        for (int i = 0; i < 200; ++i) { if (SendZmq(req2, "ipc/1.1", "GET_STATUS", ts2)["payload"].value("runner_state", "") == "IDLE") break; std::this_thread::sleep_for(std::chrono::milliseconds(5)); }

        // First run a non-welding Burst program -> must produce 0 D3 records
        ASSERT_EQ(SendZmq(req2, "ipc/1.1", "SELECT_PROGRAM_BCO", ts2, {{"program_id", "noweld_burst"}, {"src_source", "DEF NW()\n  PTP_REL {A1 2.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\nEND\n"}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
        ASSERT_EQ(SendZmq(req2, "ipc/1.1", "START_JOB", ts2, {{"allow_t1_dry_run", false}})["type"], "JOB_STARTED");
        for (int i = 0; i < 200; ++i) { if (SendZmq(req2, "ipc/1.1", "GET_STATUS", ts2)["payload"].value("orchestrator_state", "") == "COMPLETED") break; std::this_thread::sleep_for(std::chrono::milliseconds(5)); }
        EXPECT_FALSE(std::filesystem::exists(cfg2.data_root / "sessions" / cfg2.session_id / "weld_process.jsonl"));

        // Now start a live weld Burst seam and STOP_JOB mid-seam via PollOnce()
        ASSERT_EQ(SendZmq(req2, "ipc/1.1", "WELD_RECIPE_CATALOG_UPSERT", ts2, {{"slot", 1}, {"recipe_id", "mig_stop"}, {"wire_feed_mm_min", 5500.0}, {"voltage_v", 20.5}, {"current_a", 170.0}, {"travel_speed_mm_s", 12.0}})["type"], "WELD_RECIPE_UPSERTED");
        char krl2[512]{};
        std::snprintf(krl2, sizeof(krl2), "DEF V6U1_STOP()\n  ArcStart(\"mig_stop\")\n  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n  ArcEnd()\nEND\n",
                      xyz[0], xyz[1], xyz[2], rpy[2] / kDegToRad, rpy[1] / kDegToRad, rpy[0] / kDegToRad);
        ASSERT_EQ(SendZmq(req2, "ipc/1.1", "SELECT_PROGRAM_BCO", ts2, {{"program_id", "v6u1_stop_seam"}, {"src_source", krl2}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
        ASSERT_EQ(SendZmq(req2, "ipc/1.0", "SET_OPERATION_MODE", ts2, {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
        ASSERT_EQ(SendZmq(req2, "ipc/1.1", "START_JOB", ts2, {{"allow_t1_dry_run", false}})["type"], "JOB_STARTED");
        bool saw_arc_cmd = false;
        for (int i = 0; i < 100; ++i) {
            if (SendZmq(req2, "ipc/1.1", "GET_STATUS", ts2)["payload"].value("arc_enable_cmd", false)) { saw_arc_cmd = true; break; }
            std::this_thread::sleep_for(std::chrono::milliseconds(3));
        }
        ASSERT_TRUE(saw_arc_cmd);
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        ASSERT_EQ(SendZmq(req2, "ipc/1.0", "STOP_JOB", ts2)["type"], "JOB_STOPPED");
        req2.close();
        ASSERT_EQ(host2.Stop(), ipc::DaemonStatus::OK);

        const auto sdir2 = cfg2.data_root / "sessions" / cfg2.session_id;
        std::vector<dataplane::WeldProcessRecord> d3_stop;
        std::vector<dataplane::JointStateRecord> d1_stop;
        ASSERT_EQ(dataplane::WeldProcessLogger::ReadRecordsJsonl(sdir2 / "weld_process.jsonl", d3_stop), dataplane::LogStatus::OK);
        ASSERT_EQ(dataplane::JointStateLogger::ReadSessionRecordsJsonl(sdir2, d1_stop), dataplane::LogStatus::OK);
        ASSERT_GE(d3_stop.size(), 2u);
        EXPECT_EQ(d3_stop.back().state, welding::WeldState::IDLE);
        EXPECT_FALSE(d3_stop.back().arc_on);
        EXPECT_FALSE(d3_stop.back().gas_valve_on);
        uint64_t best_sk = std::numeric_limits<uint64_t>::max();
        for (const auto& j : d1_stop) {
            const uint64_t df = (j.ts_ns >= d3_stop.back().ts_ns) ? (j.ts_ns - d3_stop.back().ts_ns) : (d3_stop.back().ts_ns - j.ts_ns);
            best_sk = std::min(best_sk, df);
        }
        EXPECT_LT(best_sk, 1000000ULL);
    }
}

TEST(V6U1SafetyAndDataplaneTest, JointStateLoggerChunkRotationAndCompactNdofEncoding) {
    using namespace dataplane;
    // 1. Fail-closed max_chunk_bytes validation (< 512 B or > 64 MiB rejected)
    {
        const auto dir = MakeScratch("d1_bad_chunk");
        DiskGuardConfig too_small{}; too_small.max_chunk_bytes = 256ULL;
        DiskGuardConfig too_large{}; too_large.max_chunk_bytes = DiskGuardConfig::kMaxChunkBytes + 1ULL;
        JointStateLogger l_small(dir / "s", too_small, HealthyDiskProbe);
        JointStateLogger l_large(dir / "l", too_large, HealthyDiskProbe);
        JointStateRecord rec{}; rec.ts_ns = 1000ULL; rec.seq = 1u;
        EXPECT_FALSE(l_small.Monitor().IsConfigValid());
        EXPECT_FALSE(l_large.Monitor().IsConfigValid());
        EXPECT_EQ(l_small.AppendSample(rec), LogStatus::INVALID_ARGUMENT);
        EXPECT_EQ(l_large.AppendSample(rec), LogStatus::INVALID_ARGUMENT);
    }

    // 2. Rotation in default 0.1 mode: part 0 MUST stay joint_states.jsonl, all parts <= max_chunk_bytes, 0 loss
    const auto dir_rot = MakeScratch("d1_rot01");
    {
        DiskGuardConfig cfg{}; cfg.max_chunk_bytes = 2048ULL; cfg.compact_ndof_encoding = false;
        JointStateLogger d1(dir_rot, cfg, HealthyDiskProbe);
        for (uint32_t i = 1u; i <= 40u; ++i) {
            JointStateRecord r{};
            r.ts_ns = 1000000ULL + static_cast<uint64_t>(i) * 1000ULL;
            r.seq = i; r.active_joints = 6u;
            for (std::size_t j = 0; j < 6u; ++j) r.q_rad[j] = r.cmd_q_rad[j] = r.q11[j] = r.cmd_q11[j] = 0.01 * static_cast<double>(i + j);
            ASSERT_EQ(d1.AppendSample(r), LogStatus::OK);
        }
        d1.Close();
        ASSERT_EQ(d1.WriteHealthReport("sess_rot01"), LogStatus::OK);
        const auto h = d1.Health();
        ASSERT_GE(h.d1_chunk_count, 3u);
        ASSERT_EQ(h.d1_chunk_files.size(), static_cast<std::size_t>(h.d1_chunk_count));
        EXPECT_EQ(h.d1_chunk_files[0], "joint_states.jsonl");
        EXPECT_EQ(h.d1_chunk_files[1], "joint_states.part001.jsonl");
        EXPECT_EQ(h.d1_chunk_files[2], "joint_states.part002.jsonl");
        for (const auto& fn : h.d1_chunk_files) {
            const auto p = dir_rot / fn;
            ASSERT_TRUE(std::filesystem::exists(p));
            EXPECT_LE(std::filesystem::file_size(p), 2048ULL);
        }
        std::ifstream hin(d1.HealthReportPath(), std::ios::binary);
        const auto hj = nlohmann::json::parse(hin);
        EXPECT_EQ(hj.value("d1_chunk_count", 0u), h.d1_chunk_count);
        EXPECT_EQ(hj.value("d1_max_chunk_bytes", 0ULL), 2048ULL);
        EXPECT_FALSE(hj.value("d1_compact_encoding", true));
        EXPECT_EQ(hj["d1_chunk_files"].size(), h.d1_chunk_files.size());
    }
    std::vector<JointStateRecord> all01;
    ASSERT_EQ(JointStateLogger::ReadSessionRecordsJsonl(dir_rot, all01), LogStatus::OK);
    ASSERT_EQ(all01.size(), 40u);
    {
        std::ifstream in01(dir_rot / "joint_states.jsonl", std::ios::binary);
        std::string l01; ASSERT_TRUE(std::getline(in01, l01));
        const auto j01 = nlohmann::json::parse(l01);
        EXPECT_EQ(j01.value("schema_version", ""), "joint-state-d1/0.1");
        EXPECT_FALSE(j01.contains("q11"));  // 6R default omits redundant q11/qd11/cmd_q11 duplication
    }
    for (uint32_t i = 0u; i < 40u; ++i) {
        EXPECT_EQ(all01[i].seq, i + 1u);
        EXPECT_NEAR(all01[i].q_rad[0], 0.01 * static_cast<double>(i + 1u), 1e-12);
    }

    // 2b. MAJOR-3 regression: reopening an already-rotated session dir appends to latest part (never back into part 0)
    {
        DiskGuardConfig cfg_reopen{}; cfg_reopen.max_chunk_bytes = 2048ULL; cfg_reopen.compact_ndof_encoding = false;
        JointStateLogger d1_reopen(dir_rot, cfg_reopen, HealthyDiskProbe);
        for (uint32_t i = 41u; i <= 43u; ++i) {
            JointStateRecord r{}; r.ts_ns = 1000000ULL + static_cast<uint64_t>(i) * 1000ULL; r.seq = i; r.active_joints = 6u;
            ASSERT_EQ(d1_reopen.AppendSample(r), LogStatus::OK);
        }
        d1_reopen.Close();
        EXPECT_GE(d1_reopen.Health().d1_chunk_files.size(), 3u);
        EXPECT_EQ(d1_reopen.Health().d1_chunk_files.front(), "joint_states.jsonl");
        std::vector<JointStateRecord> all_reopen;
        ASSERT_EQ(JointStateLogger::ReadSessionRecordsJsonl(dir_rot, all_reopen), LogStatus::OK);
        ASSERT_EQ(all_reopen.size(), 43u);
        EXPECT_EQ(all_reopen.back().seq, 43u);
    }

    // 3. Gap detection fail-closed (part002 without part001 -> PARSE_ERROR)
    const auto dir_gap = MakeScratch("d1_gap");
    std::filesystem::copy_file(dir_rot / "joint_states.jsonl", dir_gap / "joint_states.jsonl");
    std::filesystem::copy_file(dir_rot / "joint_states.part002.jsonl", dir_gap / "joint_states.part002.jsonl");
    std::vector<JointStateRecord> gap_out;
    EXPECT_EQ(JointStateLogger::ReadSessionRecordsJsonl(dir_gap, gap_out), LogStatus::PARSE_ERROR);

    // 4. Compact 9-DOF encoding (joint-state-d1/0.2): zero 6+11 duplication, smaller size, lossless round-trip + rotation
    const auto dir_leg9 = MakeScratch("d1_leg9"), dir_cmp9 = MakeScratch("d1_cmp9");
    uint64_t bytes_leg9 = 0ULL, bytes_cmp9 = 0ULL;
    {
        DiskGuardConfig c_leg{}; c_leg.compact_ndof_encoding = false;
        DiskGuardConfig c_cmp{}; c_cmp.compact_ndof_encoding = true; c_cmp.max_chunk_bytes = 1536ULL;
        JointStateLogger leg(dir_leg9, c_leg, HealthyDiskProbe), cmp(dir_cmp9, c_cmp, HealthyDiskProbe);
        for (uint32_t i = 1u; i <= 25u; ++i) {
            JointStateRecord r{};
            r.ts_ns = 5000000ULL + static_cast<uint64_t>(i) * 2000ULL;
            r.seq = i; r.active_joints = 9u; r.joint_kind_mask11 = 0x0040u;
            for (std::size_t j = 0; j < 9u; ++j) {
                r.q11[j] = 0.02 * static_cast<double>(i) + 0.1 * static_cast<double>(j);
                r.qd11[j] = 0.005 * static_cast<double>(j + 1u);
                r.cmd_q11[j] = r.q11[j] + 0.001;
                if (j < 6u) { r.q_rad[j] = r.q11[j]; r.qd_rad_s[j] = r.qd11[j]; r.cmd_q_rad[j] = r.cmd_q11[j]; }
            }
            ASSERT_EQ(leg.AppendSample(r), LogStatus::OK);
            ASSERT_EQ(cmp.AppendSample(r), LogStatus::OK);
        }
        leg.Close(); cmp.Close();
        bytes_leg9 = std::filesystem::file_size(leg.JsonlPath());
        ASSERT_GE(cmp.Health().d1_chunk_count, 2u);
        for (const auto& fn : cmp.Health().d1_chunk_files) {
            const auto sz = std::filesystem::file_size(dir_cmp9 / fn);
            EXPECT_LE(sz, 1536ULL);
            bytes_cmp9 += sz;
        }
    }
    EXPECT_LT(bytes_cmp9, (bytes_leg9 * 70ULL) / 100ULL);

    // Inspect raw JSON of compact part 0: no num_joints, no q11/qd11/cmd_q11 duplication
    {
        std::ifstream in(dir_cmp9 / "joint_states.jsonl", std::ios::binary);
        std::string line;
        ASSERT_TRUE(std::getline(in, line));
        const auto j = nlohmann::json::parse(line);
        EXPECT_EQ(j.value("schema_version", ""), "joint-state-d1/0.2");
        EXPECT_FALSE(j.contains("num_joints"));
        EXPECT_FALSE(j.contains("q11"));
        EXPECT_FALSE(j.contains("qd11"));
        EXPECT_FALSE(j.contains("cmd_q11"));
        EXPECT_EQ(j.value("active_joints", 0), 9);
        EXPECT_EQ(j.value("joint_kind_mask11", 0), 64);
        EXPECT_EQ(j["q"].size(), 9u);
        EXPECT_EQ(j["qd"].size(), 9u);
        EXPECT_EQ(j["cmd_q"].size(), 9u);
    }
    std::vector<JointStateRecord> all_cmp9;
    ASSERT_EQ(JointStateLogger::ReadSessionRecordsJsonl(dir_cmp9, all_cmp9), LogStatus::OK);
    ASSERT_EQ(all_cmp9.size(), 25u);
    EXPECT_EQ(all_cmp9[24].active_joints, 9u);
    EXPECT_EQ(all_cmp9[24].joint_kind_mask11, 0x0040u);
    EXPECT_NEAR(all_cmp9[24].q11[8], 0.02 * 25.0 + 0.8, 1e-12);
    EXPECT_NEAR(all_cmp9[24].q_rad[5], 0.02 * 25.0 + 0.5, 1e-12);
    EXPECT_DOUBLE_EQ(all_cmp9[24].q11[9], 0.0);
    EXPECT_DOUBLE_EQ(all_cmp9[24].q11[10], 0.0);

    // 5. Fail-closed compact 0.2 parser negative tests (duplication, wrong length, cross-chunk non-monotonic ts)
    const auto dir_neg = MakeScratch("d1_neg02");
    {
        std::ofstream o1(dir_neg / "dup_q11.jsonl", std::ios::binary);
        o1 << "{\"schema_version\":\"joint-state-d1/0.2\",\"ts_ns\":100,\"seq\":1,\"active_joints\":6,\"joint_kind_mask11\":0,"
           << "\"q\":[0,0,0,0,0,0],\"qd\":[0,0,0,0,0,0],\"cmd_q\":[0,0,0,0,0,0],\"q11\":[0,0,0,0,0,0,0,0,0,0,0],\"safety_verdict\":0,\"violation_code\":0}\n";
    }
    std::vector<JointStateRecord> neg_out;
    EXPECT_EQ(JointStateLogger::ReadRecordsJsonl(dir_neg / "dup_q11.jsonl", neg_out), LogStatus::PARSE_ERROR);
    {
        std::ofstream o2(dir_neg / "wrong_len.jsonl", std::ios::binary);
        o2 << "{\"schema_version\":\"joint-state-d1/0.2\",\"ts_ns\":100,\"seq\":1,\"active_joints\":9,\"joint_kind_mask11\":0,"
           << "\"q\":[0,0,0,0,0,0],\"qd\":[0,0,0,0,0,0],\"cmd_q\":[0,0,0,0,0,0],\"safety_verdict\":0,\"violation_code\":0}\n";
    }
    EXPECT_EQ(JointStateLogger::ReadRecordsJsonl(dir_neg / "wrong_len.jsonl", neg_out), LogStatus::PARSE_ERROR);

    const auto dir_mono = MakeScratch("d1_mono");
    {
        std::ofstream p0(dir_mono / "joint_states.jsonl", std::ios::binary);
        p0 << "{\"schema_version\":\"joint-state-d1/0.2\",\"ts_ns\":5000,\"seq\":1,\"active_joints\":6,\"joint_kind_mask11\":0,"
           << "\"q\":[0,0,0,0,0,0],\"qd\":[0,0,0,0,0,0],\"cmd_q\":[0,0,0,0,0,0],\"safety_verdict\":0,\"violation_code\":0}\n";
        std::ofstream p1(dir_mono / "joint_states.part001.jsonl", std::ios::binary);
        p1 << "{\"schema_version\":\"joint-state-d1/0.2\",\"ts_ns\":4000,\"seq\":2,\"active_joints\":6,\"joint_kind_mask11\":0,"
           << "\"q\":[0,0,0,0,0,0],\"qd\":[0,0,0,0,0,0],\"cmd_q\":[0,0,0,0,0,0],\"safety_verdict\":0,\"violation_code\":0}\n";
    }
    EXPECT_EQ(JointStateLogger::ReadSessionRecordsJsonl(dir_mono, neg_out), LogStatus::PARSE_ERROR);

    // 6. MINOR-3 & MINOR-5 boundary checks: line > max_chunk_bytes rejected, malformed part filenames rejected
    {
        const auto dir_ov = MakeScratch("d1_oversize");
        DiskGuardConfig tiny{}; tiny.max_chunk_bytes = 512ULL; tiny.compact_ndof_encoding = false;
        JointStateLogger l_ov(dir_ov, tiny, HealthyDiskProbe);
        JointStateRecord r11{}; r11.ts_ns = 1000ULL; r11.seq = 1u; r11.active_joints = 11u;
        for (std::size_t j = 0; j < 11u; ++j) {
            r11.q11[j] = 0.123456789012345 + 0.01 * static_cast<double>(j);
            r11.qd11[j] = -0.234567890123456;
            r11.cmd_q11[j] = 0.345678901234567;
            if (j < 6u) { r11.q_rad[j] = r11.q11[j]; r11.qd_rad_s[j] = r11.qd11[j]; r11.cmd_q_rad[j] = r11.cmd_q11[j]; }
        }
        EXPECT_EQ(l_ov.AppendSample(r11), LogStatus::INVALID_ARGUMENT);
    }
    for (const char* bad_fn : {"joint_states.part.jsonl", "joint_states.part000.jsonl", "joint_states.part1.jsonl", "joint_states.partabc.jsonl"}) {
        const auto dir_bf = MakeScratch("d1_badfn");
        std::filesystem::copy_file(dir_rot / "joint_states.jsonl", dir_bf / "joint_states.jsonl");
        { std::ofstream bf(dir_bf / bad_fn, std::ios::binary); bf << "{}\n"; }
        EXPECT_EQ(JointStateLogger::ReadSessionRecordsJsonl(dir_bf, neg_out), LogStatus::PARSE_ERROR) << bad_fn;
    }
}

}  // namespace
