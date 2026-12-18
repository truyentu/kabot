#include "robotperception/policy/PerceptionDaemonHost.hpp"
#include "robotperception/pose_est/CadMeshSeamExtractor.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <chrono>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <vector>
namespace {
using namespace robotperception;
void WriteBinaryStlBox(const std::filesystem::path& path, const std::array<double, 3>& mn, const std::array<double, 3>& mx) {
    const double x0 = mn[0], y0 = mn[1], z0 = mn[2], x1 = mx[0], y1 = mx[1], z1 = mx[2];
    const float tris[12][3][3] = {
        {{float(x0), float(y0), float(z1)}, {float(x1), float(y0), float(z1)}, {float(x1), float(y1), float(z1)}},
        {{float(x0), float(y0), float(z1)}, {float(x1), float(y1), float(z1)}, {float(x0), float(y1), float(z1)}},
        {{float(x0), float(y0), float(z0)}, {float(x0), float(y1), float(z0)}, {float(x1), float(y1), float(z0)}},
        {{float(x0), float(y0), float(z0)}, {float(x1), float(y1), float(z0)}, {float(x1), float(y0), float(z0)}},
        {{float(x0), float(y0), float(z0)}, {float(x1), float(y0), float(z0)}, {float(x1), float(y0), float(z1)}},
        {{float(x0), float(y0), float(z0)}, {float(x1), float(y0), float(z1)}, {float(x0), float(y0), float(z1)}},
        {{float(x0), float(y1), float(z0)}, {float(x0), float(y1), float(z1)}, {float(x1), float(y1), float(z1)}},
        {{float(x0), float(y1), float(z0)}, {float(x1), float(y1), float(z1)}, {float(x1), float(y1), float(z0)}},
        {{float(x0), float(y0), float(z0)}, {float(x0), float(y0), float(z1)}, {float(x0), float(y1), float(z1)}},
        {{float(x0), float(y0), float(z0)}, {float(x0), float(y1), float(z1)}, {float(x0), float(y1), float(z0)}},
        {{float(x1), float(y0), float(z0)}, {float(x1), float(y1), float(z0)}, {float(x1), float(y1), float(z1)}},
        {{float(x1), float(y0), float(z0)}, {float(x1), float(y1), float(z1)}, {float(x1), float(y0), float(z1)}}};
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    char hdr[80]{}; std::memcpy(hdr, "BIN_STL_B17", 11); out.write(hdr, 80);
    const uint32_t cnt = 12u; out.write(reinterpret_cast<const char*>(&cnt), 4);
    for (int t = 0; t < 12; ++t) {
        const float nrm[3]{0.f, 0.f, 1.f}; out.write(reinterpret_cast<const char*>(nrm), 12);
        out.write(reinterpret_cast<const char*>(tris[t]), 36);
        const uint16_t attr = 0u; out.write(reinterpret_cast<const char*>(&attr), 2);
    }
}
nlohmann::json SendReq(zmq::socket_t& req, const std::string& type, const nlohmann::json& pl) {
    const std::string raw = nlohmann::json{{"schema_version", contracts::kPerceptionIpcSchema}, {"type", type}, {"correlation_id", "cid"}, {"ts_ms", 1000}, {"payload", pl}}.dump();
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep; EXPECT_TRUE(req.recv(rep, zmq::recv_flags::none));
    return nlohmann::json::parse(std::string(static_cast<const char*>(rep.data()), rep.size()));
}
}  // namespace
TEST(CadMeshSeamExtractorTest, GussetBoxRotatedSe3NoPhantomCornerAndIntraBodyFillet) {
    const auto asm_model = pose_est::BuildDefaultGussetBoxCadAssembly(1.0);
    const std::array<double, 16> t_bw{0, -1, 0, 520.0, 1, 0, 0, -30.0, 0, 0, 1, 220.0, 0, 0, 0, 1};
    pose_est::CadSeamExtractorConfig cfg{}; pose_est::CadSeamProposalBatch batch{};
    batch.review_status = "accepted";
    ASSERT_EQ(pose_est::ExtractCadMeshSeams(asm_model, t_bw, cfg, batch), contracts::PerceptionStatus::OK);
    EXPECT_EQ(batch.review_status, "proposal");
    EXPECT_GE(batch.accessible_count, 2u); EXPECT_GE(batch.occluded_count, 1u);
    bool has_open_fillet = false, has_open_butt = false, has_occluded = false;
    for (const auto& s : batch.seams) {
        EXPECT_EQ(s.review_status, "proposal");
        EXPECT_NEAR(s.localized_base_mm[0][0], -s.points_wp_mm[0][1] + 520.0, 1.0e-6);
        EXPECT_NEAR(s.localized_base_mm[0][1], s.points_wp_mm[0][0] - 30.0, 1.0e-6);
        if (std::abs(s.points_wp_mm[1][0] - 70.0) < 1.0) EXPECT_NE(s.joint_kind, pose_est::CadSeamJointKind::CORNER);
        if (s.is_accessible && s.joint_kind == pose_est::CadSeamJointKind::FILLET) has_open_fillet = true;
        if (s.is_accessible && s.joint_kind == pose_est::CadSeamJointKind::BUTT) has_open_butt = true;
        if (!s.is_accessible && s.spatial_openness_deg < cfg.min_openness_deg) has_occluded = true;
    }
    EXPECT_TRUE(has_open_fillet && has_open_butt && has_occluded);
    pose_est::CadMeshAssembly one_box{"convex_1body", {asm_model.bodies[0]}}; pose_est::CadSeamProposalBatch b1{};
    EXPECT_EQ(pose_est::ExtractCadMeshSeams(one_box, t_bw, cfg, b1), contracts::PerceptionStatus::INSUFFICIENT_INLIERS);
    pose_est::CadMeshBody l_body{"merged_l_bracket", {}};
    for (int i = 0; i < 8; ++i) {
        const double y0 = 6.25 * i, y1 = 6.25 * (i + 1);
        l_body.triangles.push_back({{{{0, y0, 0}, {30, y0, 0}, {30, y1, 0}}}, {0, 0, 1}});
        l_body.triangles.push_back({{{{0, y0, 0}, {30, y1, 0}, {0, y1, 0}}}, {0, 0, 1}});
        l_body.triangles.push_back({{{{0, y0, 0}, {0, y1, 0}, {0, y1, 30}}}, {1, 0, 0}});
        l_body.triangles.push_back({{{{0, y0, 0}, {0, y1, 30}, {0, y0, 30}}}, {1, 0, 0}});
    }
    pose_est::CadSeamProposalBatch lb{};
    ASSERT_EQ(pose_est::ExtractCadMeshSeams({"intra_1body", {l_body}}, t_bw, cfg, lb), contracts::PerceptionStatus::OK);
    ASSERT_EQ(lb.seams.size(), 1u);
    EXPECT_EQ(lb.seams[0].joint_kind, pose_est::CadSeamJointKind::FILLET);
    EXPECT_NEAR(lb.seams[0].length_mm, 50.0, 1.0e-3);
    EXPECT_NEAR(lb.seams[0].dihedral_deg, 90.0, 1.0e-3);
}
TEST(CadMeshSeamExtractorTest, VGrooveLapCornerAndStlJsonAdversarialHardening) {
    const std::filesystem::path scratch = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) / "b17_u3_stl";
    std::filesystem::create_directories(scratch);
    std::filesystem::path resolved{};
    for (const char* bad : {"../escape.stl", "C:/Windows/win.stl", "//srv/sh/a.stl", "CON.stl", "CON/plate.stl", "sub/LPT1.stl", "part.obj"})
        EXPECT_FALSE(pose_est::IsSafeRelativeStlPath(scratch, bad, resolved)) << bad;
    ASSERT_TRUE(pose_est::IsSafeRelativeStlPath(scratch, "plate_a.stl", resolved));
    WriteBinaryStlBox(scratch / "plate_a.stl", {0.0, 0.0, 0.0}, {60.0, 50.0, 10.0});
    { std::ofstream asc(scratch / "plate_lap.stl", std::ios::binary | std::ios::trunc);
      asc << "solid lap\nfacet normal 0 0 1\nouter loop\nvertex 30 0 12\nvertex 90 0 12\nvertex 90 50 12\nendloop\nendfacet\n"
          << "facet normal 0 0 1\nouter loop\nvertex 30 0 12\nvertex 90 50 12\nvertex 30 50 12\nendloop\nendfacet\nendsolid lap\n"; }
    { std::ofstream degen(scratch / "degen.stl", std::ios::binary | std::ios::trunc);
      degen << "solid d\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 5 0 0\nvertex 10 0 0\nendloop\nendfacet\nendsolid d\n"; }
    { std::ofstream nan_stl(scratch / "nan.stl", std::ios::binary | std::ios::trunc);
      char hdr[80]{}; nan_stl.write(hdr, 80); const uint32_t cnt = 1u; nan_stl.write(reinterpret_cast<const char*>(&cnt), 4);
      float payload[12]{}; payload[3] = std::numeric_limits<float>::quiet_NaN(); nan_stl.write(reinterpret_cast<const char*>(payload), 48);
      const uint16_t attr = 0u; nan_stl.write(reinterpret_cast<const char*>(&attr), 2); }
    { std::ofstream over_stl(scratch / "over65k.stl", std::ios::binary | std::ios::trunc);
      char hdr[80]{}; over_stl.write(hdr, 80); const uint32_t cnt = 65537u; over_stl.write(reinterpret_cast<const char*>(&cnt), 4);
      std::string zeros(50u * 65537u, '\0'); over_stl.write(zeros.data(), static_cast<std::streamsize>(zeros.size())); }
    pose_est::CadMeshBody bad_body{};
    for (const char* fn : {"degen.stl", "nan.stl", "over65k.stl"})
        EXPECT_NE(pose_est::LoadStlMeshBounded(scratch / fn, "bad", bad_body), contracts::PerceptionStatus::OK) << fn;
    pose_est::CadMeshBody big_mem{"big", std::vector<pose_est::CadTriangle3D>(65537u, {{{{0, 0, 0}, {10, 0, 0}, {0, 10, 0}}}, {0, 0, 1}})};
    pose_est::CadSeamProposalBatch dummy_b{}; std::string dummy_j, ec, ed;
    EXPECT_EQ(pose_est::ExtractCadMeshSeams({"big_asm", {big_mem}}, {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}, {}, dummy_b), contracts::PerceptionStatus::INVALID_ARGUMENT);
    pose_est::CadMeshAssembly bad_asm{};
    EXPECT_EQ(pose_est::ParseCadAssemblyJson(R"({"schema_version":"cad-mesh-assembly/0.1","units":{"length":123},"bodies":[]})", scratch, bad_asm), contracts::PerceptionStatus::MISSING_OR_INVALID_UNITS);
    EXPECT_FALSE(pose_est::HandleExtractCadSeamsPayload(R"({"cad_preset":123})", scratch, {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}, 1, 1, 1, "wp", "0.1", "sha", "active", dummy_b, dummy_j, ec, ed));
    EXPECT_EQ(ec, "INVALID_PAYLOAD");

    const nlohmann::json lap_doc{{"schema_version", pose_est::kCadAssemblySchema}, {"assembly_id", "lap_asm"}, {"units", {{"length", "mm"}}},
        {"bodies", nlohmann::json::array({{{"body_id", "base_stl"}, {"stl_file", "plate_a.stl"}}, {{"body_id", "top_lap"}, {"stl_file", "plate_lap.stl"}}})}};
    pose_est::CadMeshAssembly lap_asm{}; pose_est::CadSeamProposalBatch lap_batch{};
    ASSERT_EQ(pose_est::ParseCadAssemblyJson(lap_doc.dump(), scratch, lap_asm), contracts::PerceptionStatus::OK);
    ASSERT_EQ(pose_est::ExtractCadMeshSeams(lap_asm, {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}, {}, lap_batch), contracts::PerceptionStatus::OK);
    EXPECT_EQ(lap_batch.seams.front().joint_kind, pose_est::CadSeamJointKind::LAP);
    auto mk_tri = [](std::array<double, 3> a, std::array<double, 3> b, std::array<double, 3> c, std::array<double, 3> n) { return pose_est::CadTriangle3D{{a, b, c}, n}; };
    pose_est::CadMeshAssembly vg_asm{"vgroove_asm", {
        {"left_bevel", {mk_tri({-10, 0, 10}, {0, 0, 0}, {0, 50, 0}, {0.70710678, 0, 0.70710678}), mk_tri({-10, 0, 10}, {0, 50, 0}, {-10, 50, 10}, {0.70710678, 0, 0.70710678})}},
        {"right_bevel", {mk_tri({0, 0, 0}, {10, 0, 10}, {10, 50, 10}, {-0.70710678, 0, 0.70710678}), mk_tri({0, 0, 0}, {10, 50, 10}, {0, 50, 0}, {-0.70710678, 0, 0.70710678})}}}};
    pose_est::CadSeamProposalBatch vg_batch{}, corner_batch{};
    ASSERT_EQ(pose_est::ExtractCadMeshSeams(vg_asm, {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}, {}, vg_batch), contracts::PerceptionStatus::OK);
    EXPECT_EQ(vg_batch.seams[0].joint_kind, pose_est::CadSeamJointKind::V_GROOVE);
    EXPECT_NEAR(vg_batch.seams[0].dihedral_deg, 90.0, 1.0e-2);
    pose_est::CadMeshAssembly corner_asm{"corner_asm", {
        {"top_wall", {mk_tri({-20, 0, 0}, {0, 0, 0}, {0, 40, 0}, {0, 0, 1}), mk_tri({-20, 0, 0}, {0, 40, 0}, {-20, 40, 0}, {0, 0, 1})}},
        {"side_wall", {mk_tri({0, 0, -20}, {0, 40, -20}, {0, 40, 0}, {1, 0, 0}), mk_tri({0, 0, -20}, {0, 40, 0}, {0, 0, 0}, {1, 0, 0})}}}};
    ASSERT_EQ(pose_est::ExtractCadMeshSeams(corner_asm, {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}, {}, corner_batch), contracts::PerceptionStatus::OK);
    EXPECT_EQ(corner_batch.seams[0].joint_kind, pose_est::CadSeamJointKind::CORNER);
}
TEST(CadMeshSeamExtractorTest, LiveDaemonActiveCanaryProvenanceAndLogFailClosed) {
    const std::string run_tag = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    const std::filesystem::path data_dir = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) / ("b17_u3_daemon_" + run_tag);
    std::filesystem::create_directories(data_dir);
    policy::PerceptionDaemonConfig dcfg{}; dcfg.rep_endpoint = "tcp://127.0.0.1:0"; dcfg.data_dir = data_dir;
    policy::PerceptionDaemonHost host(dcfg);
    ASSERT_EQ(host.StartAsync(), policy::PerceptionDaemonStatus::OK);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.connect(host.BoundRepEndpoint());
    EXPECT_EQ(SendReq(req, "EXTRACT_CAD_SEAMS", {{"cad_preset", 999}})["payload"]["error_code"], "INVALID_PAYLOAD");
    EXPECT_EQ(SendReq(req, "EXTRACT_CAD_SEAMS", {{"use_canary", true}})["payload"]["error_code"], "NOT_FOUND");
    policy::ModelCard mc{}; mc.model_id = "cad_mesh_seam_extractor_v1"; mc.model_version = "0.2.0-rc1"; mc.params = {0.5, 30.0, 10.0, 12, 64, 7};
    const std::string sha = policy::ComputeModelManifestSha256(mc), vsha(64, 'a');
    ASSERT_EQ(SendReq(req, "REGISTER_CANARY_MODEL", {{"model_id", mc.model_id}, {"model_version", mc.model_version}, {"manifest_sha256", sha},
        {"validation_report_sha256", vsha}, {"safety_regression_passed", true}, {"holdout_rms_mm", 0.2}, {"holdout_intervention_rate", 0.05},
        {"params", {{"inlier_threshold_mm", 0.5}, {"min_dihedral_deg", 30.0}, {"min_seam_length_mm", 10.0}, {"min_plane_inliers", 12}, {"ransac_iterations", 64}, {"rng_seed", 7}}}})["type"], "CANARY_MODEL_REGISTERED");
    const auto rep_c = SendReq(req, "EXTRACT_CAD_SEAMS", {{"workpiece_frame_id", "workpiece"}, {"cad_preset", "gusset_box"}, {"only_accessible", true}, {"use_canary", true}});
    ASSERT_EQ(rep_c["type"], "CAD_SEAM_PROPOSALS");
    const auto& cp = rep_c["payload"]["cad_seam_proposals"];
    EXPECT_EQ(cp["review_status"], "proposal"); EXPECT_EQ(cp["rollout_lane"], "canary");
    EXPECT_EQ(cp["model_version"], "0.2.0-rc1"); EXPECT_EQ(cp["model_sha256"], sha);
    ASSERT_EQ(host.Stop(), policy::PerceptionDaemonStatus::OK);
    std::ifstream d9(data_dir / "ai_predictions.jsonl"); std::string line, last; while (std::getline(d9, line)) if (!line.empty()) last = line; ASSERT_FALSE(last.empty());
    line = last;
    const auto d9_j = nlohmann::json::parse(line);
    EXPECT_EQ(d9_j["model"], "cad_mesh_seam_extractor_v1"); EXPECT_EQ(d9_j["rollout_lane"], "canary");
    EXPECT_EQ(d9_j["model_sha256"], sha); EXPECT_GE(d9_j["seam_candidates"].size(), 2u);

    const std::filesystem::path bad_dir = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) / ("b17_u3_bad_d9_" + run_tag);
    std::filesystem::create_directories(bad_dir / "ai_predictions.jsonl");
    policy::PerceptionDaemonConfig bcfg{}; bcfg.rep_endpoint = "tcp://127.0.0.1:0"; bcfg.data_dir = bad_dir;
    policy::PerceptionDaemonHost bhost(bcfg); ASSERT_EQ(bhost.StartAsync(), policy::PerceptionDaemonStatus::OK);
    zmq::socket_t breq(ctx, zmq::socket_type::req); breq.connect(bhost.BoundRepEndpoint());
    EXPECT_EQ(SendReq(breq, "EXTRACT_CAD_SEAMS", {{"cad_preset", "gusset_box"}})["payload"]["error_code"], "LOG_ERROR");
    EXPECT_EQ(bhost.Stop(), policy::PerceptionDaemonStatus::LOG_ERROR);
}
