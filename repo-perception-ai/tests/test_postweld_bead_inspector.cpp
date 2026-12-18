#include "robotperception/policy/PerceptionDaemonHost.hpp"
#include "robotperception/pose_est/PostWeldBeadInspector.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
namespace {
using namespace robotperception;
using namespace robotperception::pose_est;
constexpr std::array<double, 16> kBaseToWp{1, 0, 0, 540.0, 0, 1, 0, -35.0, 0, 0, 1, 225.0, 0, 0, 0, 1};
constexpr std::array<double, 16> kFlangeToSensor{0, -1, 0, 42.0, 1, 0, 0, -15.0, 0, 0, 1, 88.0, 0, 0, 0, 1};
TEST(PostWeldBeadInspector, Iso5817PassWith22PercentSpatterAndNonZeroHiLo) {
    auto scan = BuildSyntheticPostWeldBeadScan(kBaseToWp, kFlangeToSensor, "iso5817_pass", 7, 120.0, 0.22, 0.03, 1001ULL);
    ASSERT_EQ(scan.size(), 7u);
    for (auto& st : scan)
        for (auto& p : st.points_xz_mm)
            if (p[0] > 4.2) p[1] += 1.40;
            else if (p[0] >= -4.2) p[1] += 1.40 * ((p[0] + 4.2) / 8.4);
    PostWeldBeadConfig cfg{}; cfg.T_flange_sensor = kFlangeToSensor;
    PostWeldBeadProposal prop{}; prop.review_status = "accepted_tampered";
    ASSERT_EQ(InspectPostWeldBead(scan, kBaseToWp, cfg, prop), contracts::PerceptionStatus::OK);
    EXPECT_EQ(prop.review_status, "proposal");
    EXPECT_EQ(prop.quality_class, BeadQualityClass::PASS_QUALITY);
    EXPECT_FALSE(prop.rework_permitted);
    EXPECT_EQ(prop.defect_reason, "NONE");
    EXPECT_NEAR(prop.total_arc_length_mm, 120.0, 3.0);
    EXPECT_NEAR(prop.mean_bead_width_mm, 8.4, 1.5);
    EXPECT_NEAR(prop.stations[0].hi_lo_mismatch_mm, 1.40, 0.25);
    EXPECT_GE(prop.min_reinforcement_mm, cfg.min_reinforcement_mm);
    EXPECT_LE(prop.max_reinforcement_mm, cfg.max_reinforcement_mm);
    EXPECT_LE(prop.max_undercut_mm, cfg.max_undercut_mm);
    EXPECT_GE(prop.min_toe_angle_deg, cfg.min_toe_angle_deg);
    EXPECT_GE(prop.max_spatter_outlier_ratio, 0.15);
    ASSERT_EQ(prop.spline_knots_wp_mm.size(), 7u);
}
TEST(PostWeldBeadInspector, UnderfillMShapedCraterAndEndBoundaryReworkWindow) {
    auto scan = BuildSyntheticPostWeldBeadScan(kBaseToWp, kFlangeToSensor, "iso5817_pass", 3, 10.0, 0.0, 0.01, 2002ULL);
    ASSERT_EQ(scan.size(), 3u);
    for (auto& p : scan[2].points_xz_mm) {
        const double x = p[0], ax = std::fabs(x);
        if (ax <= 4.2) {
            const double u = ax / 4.2;
            p[1] = 0.02 * x + (u >= 0.55 ? 0.48 * (1.0 - (u - 0.75) * (u - 0.75) * 8.0) : -0.85 * (1.0 - (u / 0.55) * (u / 0.55)));
        }
    }
    PostWeldBeadConfig cfg{}; cfg.T_flange_sensor = kFlangeToSensor; cfg.target_cap_reinforcement_mm = 0.80;
    PostWeldBeadProposal prop{};
    ASSERT_EQ(InspectPostWeldBead(scan, kBaseToWp, cfg, prop), contracts::PerceptionStatus::OK);
    EXPECT_EQ(prop.quality_class, BeadQualityClass::REWORK_CAP_PROPOSAL);
    EXPECT_TRUE(prop.rework_permitted && prop.trim_clamped);
    EXPECT_GT(prop.max_concavity_mm, 0.60);
    EXPECT_GE(prop.rework_start_s_mm, 0.0);
    EXPECT_LE(prop.rework_end_s_mm, prop.total_arc_length_mm + 1.0e-9);
    EXPECT_GE(prop.rework_end_s_mm - prop.rework_start_s_mm, 4.5 - 1.0e-9);
    EXPECT_GE(prop.rework_travel_trim_ratio, -kMaxBeadReworkTrimRatio - 1.0e-12);
    EXPECT_LE(prop.rework_wire_trim_ratio, kMaxBeadReworkTrimRatio + 1.0e-12);
    ASSERT_EQ(prop.rework_knots_wp_mm.size(), 4u);
    for (std::size_t i = 1; i < 4u; ++i) {
        const auto& a = prop.rework_knots_wp_mm[i - 1u]; const auto& b = prop.rework_knots_wp_mm[i];
        EXPECT_GE(std::hypot(b[0] - a[0], std::hypot(b[1] - a[1], b[2] - a[2])), 1.4);
    }
}
TEST(PostWeldBeadInspector, DeepUndercutColdLapAndMixedReworkRejectPriority) {
    PostWeldBeadConfig cfg{}; cfg.T_flange_sensor = kFlangeToSensor;
    auto mixed = BuildSyntheticPostWeldBeadScan(kBaseToWp, kFlangeToSensor, "underfill_rework", 6, 100.0, 0.10, 0.02, 3003ULL);
    const auto uc_scan = BuildSyntheticPostWeldBeadScan(kBaseToWp, kFlangeToSensor, "undercut_reject", 6, 100.0, 0.10, 0.02, 3004ULL);
    ASSERT_EQ(mixed.size(), 6u); ASSERT_EQ(uc_scan.size(), 6u);
    mixed[4] = uc_scan[4];  // Station 1..3 REWORK_CAP_PROPOSAL, Station 4 REJECT_DEFECT -> REJECT reason must win!
    PostWeldBeadProposal p_mix{};
    ASSERT_EQ(InspectPostWeldBead(mixed, kBaseToWp, cfg, p_mix), contracts::PerceptionStatus::OK);
    EXPECT_EQ(p_mix.quality_class, BeadQualityClass::REJECT_DEFECT);
    EXPECT_FALSE(p_mix.rework_permitted);
    EXPECT_EQ(p_mix.defect_reason, "ISO5817_UNDERCUT_EXCEEDED");
    EXPECT_DOUBLE_EQ(p_mix.rework_wire_trim_ratio, 0.0);
    const auto coldlap_scan = BuildSyntheticPostWeldBeadScan(kBaseToWp, kFlangeToSensor, "cold_lap_reject", 6, 100.0, 0.05, 0.01, 4004ULL);
    PostWeldBeadProposal p_cl{};
    ASSERT_EQ(InspectPostWeldBead(coldlap_scan, kBaseToWp, cfg, p_cl), contracts::PerceptionStatus::OK);
    EXPECT_EQ(p_cl.quality_class, BeadQualityClass::REJECT_DEFECT);
    EXPECT_EQ(p_cl.defect_reason, "ISO5817_TOE_ANGLE_COLD_LAP");
    EXPECT_LT(p_cl.min_toe_angle_deg, 95.0);
}
TEST(PostWeldBeadInspector, FailClosedOnNonRigidTransformsNaNAndExcessSpatter) {
    auto scan = BuildSyntheticPostWeldBeadScan(kBaseToWp, kFlangeToSensor, "iso5817_pass", 5, 90.0, 0.0, 0.01, 5005ULL);
    ASSERT_EQ(scan.size(), 5u);
    PostWeldBeadConfig cfg{}; cfg.T_flange_sensor = kFlangeToSensor;
    PostWeldBeadProposal sent{}; sent.proposal_id = "keep_me";
    auto bad_tf = kBaseToWp; bad_tf[0] = 2.0;
    EXPECT_EQ(InspectPostWeldBead(scan, bad_tf, cfg, sent), contracts::PerceptionStatus::INVALID_TRANSFORM);
    auto bad_cfg = cfg; bad_cfg.T_flange_sensor[5] = 0.2;
    EXPECT_EQ(InspectPostWeldBead(scan, kBaseToWp, bad_cfg, sent), contracts::PerceptionStatus::INVALID_TRANSFORM);
    auto bad_st = scan; bad_st[1].T_base_flange[10] = -1.0;
    EXPECT_EQ(InspectPostWeldBead(bad_st, kBaseToWp, cfg, sent), contracts::PerceptionStatus::INVALID_TRANSFORM);
    auto nan_scan = scan; nan_scan[2].points_xz_mm[10][1] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(InspectPostWeldBead(nan_scan, kBaseToWp, cfg, sent), contracts::PerceptionStatus::INVALID_ARGUMENT);
    EXPECT_TRUE(BuildSyntheticPostWeldBeadScan(kBaseToWp, kFlangeToSensor, "iso5817_pass", 5, 90.0, 0.55, 0.02, 6006ULL).empty());
    auto corrupted = scan;
    for (std::size_t i = 0; i < corrupted[1].points_xz_mm.size(); i += 2u) corrupted[1].points_xz_mm[i][1] += 15.0;
    EXPECT_EQ(InspectPostWeldBead(corrupted, kBaseToWp, cfg, sent), contracts::PerceptionStatus::OUTLIER_DOMINATED);
    EXPECT_EQ(sent.proposal_id, "keep_me");
}
TEST(PostWeldBeadInspector, DaemonHostExplicitStationsD9LogAndLogErrorFailClosed) {
    const auto base = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) /
                      ("b19_u3_bead_ipc_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto dir = base / "data";
    std::filesystem::create_directories(dir);
    policy::PerceptionDaemonConfig dcfg{}; dcfg.rep_endpoint = "tcp://127.0.0.1:0"; dcfg.data_dir = dir;
    policy::PerceptionDaemonHost host(dcfg);
    ASSERT_EQ(host.StartAsync(), policy::PerceptionDaemonStatus::OK);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::rcvtimeo, 2000); req.connect(host.BoundRepEndpoint());
    auto call = [&](const std::string& type, const std::string& cid, nlohmann::json pl) {
        const std::string wire = nlohmann::json{{"schema_version", contracts::kPerceptionIpcSchema},
            {"type", type}, {"correlation_id", cid}, {"ts_ms", 12345}, {"payload", std::move(pl)}}.dump();
        req.send(zmq::buffer(wire), zmq::send_flags::none);
        zmq::message_t rep; EXPECT_TRUE(req.recv(rep, zmq::recv_flags::none).has_value());
        return nlohmann::json::parse(std::string(static_cast<const char*>(rep.data()), rep.size()));
    };
    ASSERT_EQ(call("SET_SENSOR_CALIBRATION", "c-cal", {{"calibration_id", "laser_qc_01"}, {"T_flange_sensor", kFlangeToSensor}}).value("type", ""), "SENSOR_CALIBRATION_ACK");
    const auto rw_rep = call("INSPECT_WELD_BEAD", "c-rw", {{"workpiece_frame_id", "workpiece"}, {"seam_id", "cap_01"},
        {"bead_preset", "underfill_rework"}, {"station_count", 7}, {"max_reinforcement_mm", 2.0}});
    ASSERT_EQ(rw_rep.value("type", ""), "WELD_BEAD_INSPECTION");
    EXPECT_EQ(rw_rep["payload"]["weld_bead_inspection"].value("quality_class", ""), "REWORK_CAP_PROPOSAL");
    const auto low_cap_rep = call("INSPECT_WELD_BEAD", "c-lowcap", {{"workpiece_frame_id", "workpiece"}, {"seam_id", "cap_01b"},
        {"bead_preset", "iso5817_pass"}, {"station_count", 5}, {"max_reinforcement_mm", 1.25}});
    ASSERT_EQ(low_cap_rep.value("type", ""), "WELD_BEAD_INSPECTION");
    EXPECT_EQ(low_cap_rep["payload"]["weld_bead_inspection"].value("defect_reason", ""), "ISO5817_EXCESS_REINFORCEMENT");
    const auto exp_scan = BuildSyntheticPostWeldBeadScan(
        {1, 0, 0, 520.0, 0, 1, 0, 0.0, 0, 0, 1, 220.0, 0, 0, 0, 1}, kFlangeToSensor, "iso5817_pass", 4, 80.0, 0.15, 0.02, 7007ULL);
    nlohmann::json st_json = nlohmann::json::array();
    for (const auto& s : exp_scan) st_json.push_back({{"T_base_flange", s.T_base_flange}, {"points_xz_mm", s.points_xz_mm}});
    const auto ex_rep = call("INSPECT_WELD_BEAD", "c-ex", {{"workpiece_frame_id", "workpiece"}, {"seam_id", "cap_02"}, {"stations", std::move(st_json)}});
    ASSERT_EQ(ex_rep.value("type", ""), "WELD_BEAD_INSPECTION");
    EXPECT_EQ(ex_rep["payload"]["weld_bead_inspection"].value("quality_class", ""), "PASS_QUALITY");
    EXPECT_EQ(host.Stop(), policy::PerceptionDaemonStatus::OK);
    std::ifstream d9(dir / "ai_predictions.jsonl"); ASSERT_TRUE(d9.is_open());
    std::string line; int count = 0;
    while (std::getline(d9, line)) if (!line.empty()) { EXPECT_EQ(nlohmann::json::parse(line).value("model", ""), "postweld_bead_inspector_v1"); ++count; }
    EXPECT_EQ(count, 3);
    const auto blocked_file = base / "not_a_directory.txt";
    { std::ofstream f(blocked_file); f << "x"; }
    policy::ModelRegistry reg(base / "reg"); ASSERT_EQ(reg.LoadOrInitDefault(), policy::RegistryStatus::OK);
    scene_graph::WorldSnapshot ws{};
    contracts::FrameEdge wp{"workpiece", "base", {1, 0, 0, 520.0, 0, 1, 0, 0.0, 0, 0, 1, 220.0, 0, 0, 0, 1}};
    ASSERT_EQ(scene_graph::WorldSnapshot::BuildValidated(100ULL, 1ULL, "test", {wp}, {}, ws), contracts::PerceptionStatus::OK);
    uint64_t seq = 0; bool log_ok = true;
    const auto err_str = HandleInspectWeldBeadIpc(R"({"workpiece_frame_id":"workpiece","bead_preset":"iso5817_pass"})",
        "c-logerr", 10, 1000ULL, blocked_file, kFlangeToSensor, "cal", reg, false, ws, seq, log_ok);
    EXPECT_FALSE(log_ok);
    EXPECT_EQ(seq, 0ULL);
    EXPECT_EQ(nlohmann::json::parse(err_str)["payload"].value("error_code", ""), "LOG_ERROR");
}
}  // namespace
