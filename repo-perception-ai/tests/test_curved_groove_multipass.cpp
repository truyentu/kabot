#include "robotperception/policy/PerceptionDaemonHost.hpp"
#include "robotperception/pose_est/CurvedGrooveMultiPassExtractor.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

namespace {
using namespace robotperception;
constexpr double kPi = 3.14159265358979323846;

nlohmann::json SendReq(zmq::socket_t& req, const std::string& type, const nlohmann::json& pl) {
    const std::string raw = nlohmann::json{
        {"schema_version", contracts::kPerceptionIpcSchema}, {"type", type}, {"correlation_id", "cid_u3"}, {"ts_ms", 1234}, {"payload", pl}}.dump();
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    EXPECT_TRUE(req.recv(rep, zmq::recv_flags::none));
    return nlohmann::json::parse(std::string(static_cast<const char*>(rep.data()), rep.size()));
}
}  // namespace

TEST(CurvedGrooveMultiPassTest, CrossSectionAccuracySpikeFilterCurvaturePreservationAnd20PctCap) {
    const std::array<double, 16> t_bw{0.0, -1.0, 0.0, 520.0, 1.0, 0.0, 0.0, -30.0, 0.0, 0.0, 1.0, 220.0, 0.0, 0.0, 0.0, 1.0};
    const std::array<double, 16> t_fs{1.0, 0.0, 0.0, 25.0, 0.0, 1.0, 0.0, -10.0, 0.0, 0.0, 1.0, 85.0, 0.0, 0.0, 0.0, 1.0};
    const auto stations = pose_est::BuildSyntheticCurvedVGrooveScan(t_bw, t_fs, 7, 180.0, 72.0, 9.0, 1.8, 0.02, 20261127ULL);
    ASSERT_EQ(stations.size(), 7u);

    pose_est::CurvedGrooveConfig cfg{};
    cfg.T_flange_sensor = t_fs;
    cfg.nominal_bead_area_mm2 = 14.0;
    pose_est::CurvedGrooveProposal prop{};
    prop.review_status = "accepted";  // Must be overridden to "proposal" (ADR-004)
    ASSERT_EQ(pose_est::AnalyzeCurvedGrooveMultiPass(stations, t_bw, cfg, prop), contracts::PerceptionStatus::OK);
    EXPECT_EQ(prop.review_status, "proposal");
    ASSERT_EQ(prop.stations.size(), 7u);
    EXPECT_NEAR(prop.total_arc_length_mm, 180.0 * (72.0 * kPi / 180.0), 4.5);

    const double tan_bevel = std::tan(kPi / 6.0);
    for (std::size_t k = 0; k < prop.stations.size(); ++k) {
        const double u = static_cast<double>(k) / 6.0, th = u * (72.0 * kPi / 180.0);
        const double true_d = 9.0 * (1.0 + 0.08 * std::sin(kPi * u)), true_g = 1.8 * (1.0 + 0.12 * std::sin(kPi * u));
        const std::array<double, 3> true_root{180.0 * std::sin(th), 180.0 * (1.0 - std::cos(th)), 12.0 * std::sin(th)};
        const auto& st = prop.stations[k];
        const auto& kw = prop.spline_knots_wp_mm[k];
        const auto& kb = prop.spline_knots_base_mm[k];
        EXPECT_LT(std::hypot(kw[0] - true_root[0], std::hypot(kw[1] - true_root[1], kw[2] - true_root[2])), 0.25);
        EXPECT_NEAR(st.area_mm2, true_d * (true_g + true_d * tan_bevel), 3.0);
        const double ndt = st.surface_normal_wp[0] * st.seam_tangent_wp[0] + st.surface_normal_wp[1] * st.seam_tangent_wp[1] +
                           st.surface_normal_wp[2] * st.seam_tangent_wp[2];
        EXPECT_LT(std::fabs(ndt), 1.0e-9);
        EXPECT_NEAR(kb[0], -kw[1] + 520.0, 1.0e-6);
        EXPECT_NEAR(kb[1], kw[0] - 30.0, 1.0e-6);
        EXPECT_NEAR(kb[2], kw[2] + 220.0, 1.0e-6);
    }

    ASSERT_GE(prop.passes.size(), 3u);
    EXPECT_EQ(prop.passes.front().role, pose_est::GroovePassRole::ROOT);
    EXPECT_EQ(prop.passes.back().role, pose_est::GroovePassRole::CAP);
    for (std::size_t p = 0; p < prop.passes.size(); ++p) {
        EXPECT_EQ(prop.passes[p].review_status, "proposal");
        if (p > 0u) EXPECT_GT(prop.passes[p].delta_z_mm, prop.passes[p - 1u].delta_z_mm);
        EXPECT_LT(prop.passes[p].delta_z_mm, 9.5);
    }

    // Isolated spatter/glint spikes at groove bottom (-450 mm) & boundary i=0 (-20 mm) must NOT corrupt 3D Z
    auto spike_st = stations;
    spike_st[3].points_xz_mm[40][1] = -450.0;
    spike_st[2].points_xz_mm.front()[1] = -20.0;
    spike_st[2].points_xz_mm.back()[1] = -20.0;
    pose_est::CurvedGrooveProposal sp_prop{};
    ASSERT_EQ(pose_est::AnalyzeCurvedGrooveMultiPass(spike_st, t_bw, cfg, sp_prop), contracts::PerceptionStatus::OK);
    for (std::size_t k = 0; k < 7u; ++k) {
        EXPECT_LT(std::hypot(sp_prop.spline_knots_wp_mm[k][0] - prop.spline_knots_wp_mm[k][0],
                             std::hypot(sp_prop.spline_knots_wp_mm[k][1] - prop.spline_knots_wp_mm[k][1],
                                        sp_prop.spline_knots_wp_mm[k][2] - prop.spline_knots_wp_mm[k][2])), 0.25);
    }

    // Extreme area variation across stations must clamp trim strictly at 0.20
    auto extreme_stations = stations;
    for (auto& pt : extreme_stations[3].points_xz_mm) if (pt[1] < -1.0) pt[1] *= 2.1;
    pose_est::CurvedGrooveProposal ext_prop{};
    ASSERT_EQ(pose_est::AnalyzeCurvedGrooveMultiPass(extreme_stations, t_bw, cfg, ext_prop), contracts::PerceptionStatus::OK);
    EXPECT_TRUE(ext_prop.stations[3].trim_clamped);
    EXPECT_DOUBLE_EQ(std::fabs(ext_prop.stations[3].travel_speed_trim_ratio), pose_est::kMaxGrooveAdaptiveTrimRatio);
    EXPECT_DOUBLE_EQ(std::fabs(ext_prop.stations[3].wire_feed_trim_ratio), pose_est::kMaxGrooveAdaptiveTrimRatio);
}

TEST(CurvedGrooveMultiPassTest, FailClosedTransactionalOnBadTransformsFoldedStationsGapAndNaN) {
    const std::array<double, 16> id{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    const auto stations = pose_est::BuildSyntheticCurvedVGrooveScan(id, id, 5, 160.0, 35.0, 8.0, 1.5, 0.01, 42ULL);
    ASSERT_EQ(stations.size(), 5u);
    pose_est::CurvedGrooveConfig cfg{};
    pose_est::CurvedGrooveProposal prop{};
    prop.proposal_id = "keep_sentinel";

    EXPECT_EQ(pose_est::AnalyzeCurvedGrooveMultiPass({stations[0], stations[1]}, id, cfg, prop), contracts::PerceptionStatus::INVALID_ARGUMENT);
    auto bad_tf = id; bad_tf[0] = 2.0;
    EXPECT_EQ(pose_est::AnalyzeCurvedGrooveMultiPass(stations, bad_tf, cfg, prop), contracts::PerceptionStatus::INVALID_TRANSFORM);
    auto bad_st_tf = stations; bad_st_tf[2].T_base_flange[5] = -1.0;
    EXPECT_EQ(pose_est::AnalyzeCurvedGrooveMultiPass(bad_st_tf, id, cfg, prop), contracts::PerceptionStatus::INVALID_TRANSFORM);
    auto nan_st = stations; nan_st[2].points_xz_mm[5][1] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(pose_est::AnalyzeCurvedGrooveMultiPass(nan_st, id, cfg, prop), contracts::PerceptionStatus::INVALID_ARGUMENT);
    auto hilo_st = stations;
    for (auto& pt : hilo_st[2].points_xz_mm) if (pt[0] > 4.0) pt[1] += 6.0;
    EXPECT_EQ(pose_est::AnalyzeCurvedGrooveMultiPass(hilo_st, id, cfg, prop), contracts::PerceptionStatus::OUTLIER_DOMINATED);
    auto gap_cfg = cfg; gap_cfg.max_root_gap_mm = 0.4;
    EXPECT_EQ(pose_est::AnalyzeCurvedGrooveMultiPass(stations, id, gap_cfg, prop), contracts::PerceptionStatus::OUTLIER_DOMINATED);
    auto folded_st = std::vector<pose_est::CurvedGrooveProfileStation>{stations[0], stations[3], stations[1]};
    EXPECT_EQ(pose_est::AnalyzeCurvedGrooveMultiPass(folded_st, id, cfg, prop), contracts::PerceptionStatus::INVALID_ARGUMENT);
    EXPECT_EQ(prop.proposal_id, "keep_sentinel");
}

TEST(CurvedGrooveMultiPassTest, LiveDaemonSensorCalibCanaryProvenanceAndD9FailClosed) {
    const std::string tag = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    const std::filesystem::path data_dir = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) / ("b18_u3_daemon_" + tag);
    std::filesystem::create_directories(data_dir);
    policy::PerceptionDaemonConfig dcfg{};
    dcfg.rep_endpoint = "tcp://127.0.0.1:0"; dcfg.data_dir = data_dir;
    policy::PerceptionDaemonHost host(dcfg);
    ASSERT_EQ(host.StartAsync(), policy::PerceptionDaemonStatus::OK);

    zmq::context_t ctx(1);
    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::rcvtimeo, 2000); req.set(zmq::sockopt::sndtimeo, 2000);
    req.connect(host.BoundRepEndpoint());

    EXPECT_EQ(SendReq(req, "ANALYZE_CURVED_GROOVE", {{"groove_preset", "unknown_xyz"}})["payload"]["error_code"], "INVALID_PAYLOAD");
    EXPECT_EQ(SendReq(req, "ANALYZE_CURVED_GROOVE", {{"workpiece_frame_id", "base"}})["payload"]["error_code"], "INVALID_FRAME_GRAPH");
    EXPECT_EQ(SendReq(req, "ANALYZE_CURVED_GROOVE", {{"use_canary", true}})["payload"]["error_code"], "NOT_FOUND");

    const std::array<double, 16> t_fs{1, 0, 0, 15.0, 0, 1, 0, -5.0, 0, 0, 1, 70.0, 0, 0, 0, 1};
    ASSERT_EQ(SendReq(req, "SET_SENSOR_CALIBRATION", {{"calibration_id", "laser_cal_07"}, {"T_flange_sensor", t_fs}})["type"], "SENSOR_CALIBRATION_ACK");

    policy::ModelCard mc{};
    mc.model_id = "curved_groove_multipass_v1"; mc.model_version = "0.3.0-canary"; mc.params = {0.5, 30.0, 10.0, 12, 64, 9};
    const std::string sha = policy::ComputeModelManifestSha256(mc), vsha(64, 'b');
    ASSERT_EQ(SendReq(req, "REGISTER_CANARY_MODEL", {
        {"model_id", mc.model_id}, {"model_version", mc.model_version}, {"manifest_sha256", sha},
        {"validation_report_sha256", vsha}, {"safety_regression_passed", true}, {"holdout_rms_mm", 0.18},
        {"holdout_intervention_rate", 0.04}, {"params", {{"inlier_threshold_mm", 0.5}, {"min_dihedral_deg", 30.0},
        {"min_seam_length_mm", 10.0}, {"min_plane_inliers", 12}, {"ransac_iterations", 64}, {"rng_seed", 9}}}})["type"],
        "CANARY_MODEL_REGISTERED");

    const auto rep = SendReq(req, "ANALYZE_CURVED_GROOVE", {
        {"workpiece_frame_id", "workpiece"}, {"groove_preset", "curved_pipe_v_groove"},
        {"station_count", 7}, {"base_depth_mm", 8.5}, {"noise_sigma_mm", 0.0}, {"use_canary", true}});
    ASSERT_EQ(rep["type"], "CURVED_GROOVE_PROPOSAL");
    const auto& gp = rep["payload"]["curved_groove_proposal"];
    EXPECT_EQ(gp["review_status"], "proposal");
    EXPECT_EQ(gp["rollout_lane"], "canary");
    EXPECT_EQ(gp["sensor_calibration_id"], "laser_cal_07");
    EXPECT_EQ(gp["model_sha256"], sha);

    const auto raw_st = pose_est::BuildSyntheticCurvedVGrooveScan(
        {1, 0, 0, 520.0, 0, 1, 0, 0.0, 0, 0, 1, 220.0, 0, 0, 0, 1}, t_fs, 4, 150.0, 30.0, 7.5, 1.4, 0.01, 77ULL);
    nlohmann::json st_json = nlohmann::json::array();
    for (const auto& s : raw_st) st_json.push_back({{"T_base_flange", s.T_base_flange}, {"points_xz_mm", s.points_xz_mm}});
    const auto rep_raw = SendReq(req, "ANALYZE_CURVED_GROOVE", {{"workpiece_frame_id", "workpiece"}, {"stations", std::move(st_json)}});
    ASSERT_EQ(rep_raw["type"], "CURVED_GROOVE_PROPOSAL");
    EXPECT_NEAR(rep_raw["payload"]["curved_groove_proposal"]["spline_knots_wp_mm"][0][0].get<double>(), 0.0, 0.25);
    ASSERT_EQ(host.Stop(), policy::PerceptionDaemonStatus::OK);

    std::ifstream d9(data_dir / "ai_predictions.jsonl");
    std::vector<nlohmann::json> recs; std::string line;
    while (std::getline(d9, line)) if (!line.empty()) recs.push_back(nlohmann::json::parse(line));
    ASSERT_EQ(recs.size(), 2u);
    EXPECT_EQ(recs[0]["rollout_lane"], "canary");
    EXPECT_EQ(recs[1]["rollout_lane"], "active");

    const std::filesystem::path bad_dir = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) / ("b18_u3_bad_d9_" + tag);
    std::filesystem::create_directories(bad_dir / "ai_predictions.jsonl");
    policy::PerceptionDaemonHost bhost({{"tcp://127.0.0.1:0"}, bad_dir});
    ASSERT_EQ(bhost.StartAsync(), policy::PerceptionDaemonStatus::OK);
    zmq::socket_t breq(ctx, zmq::socket_type::req);
    breq.set(zmq::sockopt::rcvtimeo, 2000); breq.connect(bhost.BoundRepEndpoint());
    EXPECT_EQ(SendReq(breq, "ANALYZE_CURVED_GROOVE", {{"groove_preset", "curved_pipe_v_groove"}})["payload"]["error_code"], "LOG_ERROR");
    EXPECT_EQ(bhost.Stop(), policy::PerceptionDaemonStatus::LOG_ERROR);
}
