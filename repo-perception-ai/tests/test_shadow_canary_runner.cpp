#include "robotperception/policy/PerceptionDaemonHost.hpp"
#include "robotperception/policy/ShadowCanaryRunner.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {
using namespace robotperception::contracts;
using namespace robotperception::policy;
using namespace robotperception::pose_est;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

nlohmann::json SendPerc(zmq::socket_t& req, const std::string& type, const std::string& cid,
                        nlohmann::json payload = nlohmann::json::object()) {
    const std::string raw = nlohmann::json{
        {"schema_version", kPerceptionIpcSchema}, {"type", type}, {"correlation_id", cid},
        {"ts_ms", 100}, {"payload", std::move(payload)}}.dump();
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    if (!req.recv(rep, zmq::recv_flags::none)) return nlohmann::json::object();
    return nlohmann::json::parse(rep.to_string(), nullptr, false);
}

ModelCard MakeValidCanaryCard(const std::string& ver = "0.2.0", double inl_thr = 1.2) {
    ModelCard c{};
    c.model_id = "ransac_fillet_canary";
    c.model_version = ver;
    c.params.inlier_threshold_mm = inl_thr;
    c.params.ransac_iterations = 480;
    c.params.rng_seed = 0xB22001ULL;
    c.validation_report_sha256 = ComputeSha256Hex("b22_val_report_" + ver);
    c.manifest_sha256 = ComputeModelManifestSha256(c);
    c.safety_regression_passed = true;
    c.holdout_rms_mm = 0.14;
    c.holdout_intervention_rate = 0.03;
    return c;
}

nlohmann::json CardToRegPayload(const ModelCard& c) {
    return {{"model_id", c.model_id}, {"model_version", c.model_version},
            {"params", {{"inlier_threshold_mm", c.params.inlier_threshold_mm}, {"min_dihedral_deg", c.params.min_dihedral_deg},
                        {"min_seam_length_mm", c.params.min_seam_length_mm}, {"min_plane_inliers", c.params.min_plane_inliers},
                        {"ransac_iterations", c.params.ransac_iterations}, {"rng_seed", c.params.rng_seed}}},
            {"manifest_sha256", c.manifest_sha256}, {"validation_report_sha256", c.validation_report_sha256},
            {"safety_regression_passed", c.safety_regression_passed}, {"holdout_rms_mm", c.holdout_rms_mm},
            {"holdout_intervention_rate", c.holdout_intervention_rate}};
}

std::vector<nlohmann::json> ReadD9Lines(const std::filesystem::path& data_dir) {
    std::vector<nlohmann::json> out;
    std::ifstream in(data_dir / "ai_predictions.jsonl", std::ios::binary);
    for (std::string line; std::getline(in, line);) {
        if (!line.empty()) out.push_back(nlohmann::json::parse(line));
    }
    return out;
}
}  // namespace

TEST(ShadowCanaryTest, PoseDeltaSe3ExactMathAndInvalidRejection) {
    const std::array<double, 16> base{1, 0, 0, 500.0, 0, 1, 0, 100.0, 0, 0, 1, 200.0, 0, 0, 0, 1};
    const double th = 3.5 * kDegToRad;
    const std::array<double, 16> shifted{
        std::cos(th), -std::sin(th), 0.0, 503.0,
        std::sin(th),  std::cos(th), 0.0, 104.0,
        0.0,           0.0,          1.0, 200.0,
        0.0,           0.0,          0.0, 1.0};
    const auto d = ComputePoseDeltaSe3(base, shifted);
    ASSERT_TRUE(d.valid);
    EXPECT_NEAR(d.delta_mm, 5.0, 1.0e-9);
    EXPECT_NEAR(d.delta_deg, 3.5, 1.0e-6);

    auto bad_reflect = base; bad_reflect[0] = -1.0;  // det = -1
    EXPECT_FALSE(ComputePoseDeltaSe3(base, bad_reflect).valid);
    auto bad_nan = base; bad_nan[3] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(ComputePoseDeltaSe3(base, bad_nan).valid);
}

TEST(ShadowCanaryTest, QualityMetricsDefaultShadowD9AuditAndModeToggle) {
    const auto scratch = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) /
                         ("b22u1_shadow_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    PerceptionDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.data_dir = scratch / "d9";
    PerceptionDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), PerceptionDaemonStatus::OK);

    zmq::context_t ctx(1);
    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 2500);
    req.connect(host.BoundRepEndpoint());

    // Default SHADOW_CANARY mode is enabled
    const auto st0 = SendPerc(req, "GET_CANARY_SHADOW_STATE", "s0");
    ASSERT_EQ(st0.value("type", ""), "CANARY_SHADOW_STATE");
    EXPECT_TRUE(st0["payload"].value("shadow_canary_enabled", false));
    EXPECT_FALSE(st0["payload"].value("has_canary", true));

    // Invalid SET_CANARY_SHADOW_MODE payloads rejected fail-closed
    EXPECT_EQ(SendPerc(req, "SET_CANARY_SHADOW_MODE", "s-bad1", {{"enabled", "yes"}}).value("type", ""), "ERROR");
    EXPECT_EQ(SendPerc(req, "SET_CANARY_SHADOW_MODE", "s-bad2", {{"enabled", true}, {"budget_ms", 5}}).value("type", ""), "ERROR");
    EXPECT_EQ(SendPerc(req, "SET_CANARY_SHADOW_MODE", "s-bad3", {{"enabled", true}, {"budget_ms", 600}}).value("type", ""), "ERROR");

    // Register Canary -> shadow mode runs by default on Active LOCATE_WORKPIECE_6D and SCAN_EXTRACT_SEAM
    const auto card = MakeValidCanaryCard("0.2.0", 1.25);
    ASSERT_EQ(SendPerc(req, "REGISTER_CANARY_MODEL", "reg1", CardToRegPayload(card)).value("type", ""), "CANARY_MODEL_REGISTERED");
    ASSERT_EQ(SendPerc(req, "SET_CANARY_SHADOW_MODE", "sm1", {{"enabled", true}, {"budget_ms", 250}}).value("type", ""), "CANARY_SHADOW_MODE_UPDATED");

    const auto lp = SendPerc(req, "LOCATE_WORKPIECE_6D", "loc1",
                             {{"workpiece_frame_id", "workpiece"}, {"synthetic_offset_xyz_mm", {3.0, -2.0, 1.5}}, {"synthetic_offset_rpy_deg", {0.5, -0.4, 1.2}}});
    ASSERT_EQ(lp.value("type", ""), "WORKPIECE_POSE_PROPOSAL");
    const auto& wp_p = lp["payload"]["workpiece_pose_proposal"];
    EXPECT_EQ(wp_p.value("review_status", ""), "proposal");
    EXPECT_GT(wp_p.value("inlier_ratio", 0.0), 0.70);
    EXPECT_LT(wp_p.value("icp_rms_mm", 99.0), 1.0);
    EXPECT_GT(wp_p.value("confidence", 0.0), 0.65);
    EXPECT_GT(wp_p.value("latency_ms", 0.0), 0.0);

    const auto sp = SendPerc(req, "SCAN_EXTRACT_SEAM", "sc1", {{"fixture_preset", "fillet_clean"}, {"seam_length_mm", 30.0}});
    ASSERT_EQ(sp.value("type", ""), "SEAM_PROPOSAL");
    const auto& seam_p = sp["payload"]["seam_proposal"];
    EXPECT_GT(seam_p.value("inlier_ratio", 0.0), 0.70);
    EXPECT_GE(seam_p.value("icp_rms_mm", -1.0), 0.0);
    EXPECT_GT(seam_p.value("latency_ms", 0.0), 0.0);

    ASSERT_TRUE(host.DrainShadowCanary(3000u));
    const auto rows = ReadD9Lines(cfg.data_dir);
    ASSERT_GE(rows.size(), 4u);  // 2 active + 2 shadow_canary
    uint64_t prev_ts = 0;
    int shadow_cnt = 0;
    for (const auto& r : rows) {
        EXPECT_EQ(r.value("schema_version", ""), "ai-d9/0.1");
        const uint64_t ts = r.value("ts_ns", 0ULL);
        EXPECT_GT(ts, prev_ts);
        prev_ts = ts;
        if (r.value("role", "") == "shadow_canary") {
            ++shadow_cnt;
            EXPECT_TRUE(r.contains("active_pose") && r["active_pose"].is_array() && r["active_pose"].size() == 16u);
            EXPECT_TRUE(r.contains("canary_pose") && r["canary_pose"].is_array() && r["canary_pose"].size() == 16u);
            EXPECT_TRUE(r.contains("delta_mm") && r["delta_mm"].is_number());
            EXPECT_TRUE(r.contains("delta_deg") && r["delta_deg"].is_number());
            EXPECT_GT(r.value("canary_latency_ms", 0.0), 0.0);
            EXPECT_EQ(r.value("model_sha256", ""), card.manifest_sha256);
        }
    }
    EXPECT_EQ(shadow_cnt, 2);

    // Turning OFF shadow mode suppresses further shadow records
    ASSERT_EQ(SendPerc(req, "SET_CANARY_SHADOW_MODE", "sm-off", {{"enabled", false}}).value("type", ""), "CANARY_SHADOW_MODE_UPDATED");
    const std::size_t before_off = ReadD9Lines(cfg.data_dir).size();
    ASSERT_EQ(SendPerc(req, "SCAN_EXTRACT_SEAM", "sc2", {{"fixture_preset", "fillet_clean"}}).value("type", ""), "SEAM_PROPOSAL");
    ASSERT_TRUE(host.DrainShadowCanary(500u));
    EXPECT_EQ(ReadD9Lines(cfg.data_dir).size(), before_off + 1u);

    req.close();
    ASSERT_EQ(host.Stop(), PerceptionDaemonStatus::OK);
}

TEST(ShadowCanaryTest, FaultTimeoutCrashInCanaryHasZeroImpactOnActiveLatencyAndPose) {
    const auto scratch = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) /
                         ("b22u1_iso_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    PerceptionDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.data_dir = scratch / "d9";
    PerceptionDaemonHost host(cfg);

    std::atomic<int> fault_mode{0};  // 1=slow 650ms timeout, 2=throw exception, 3=NaN/invalid SE3, 4=known +3/+4mm +2deg
    host.SetShadowCanaryTestHook([&](const std::string&, const ModelCard&, std::array<double, 16>& pose,
                                     double& conf, double& inl, double& rms) -> bool {
        const int fm = fault_mode.load(std::memory_order_acquire);
        if (fm == 1) { std::this_thread::sleep_for(std::chrono::milliseconds(650)); return true; }
        if (fm == 2) throw std::runtime_error("simulated_canary_crash");
        if (fm == 3) { pose[3] = std::numeric_limits<double>::quiet_NaN(); return true; }
        if (fm == 4) {
            const double th = 2.0 * kDegToRad;
            const std::array<double, 16> d{std::cos(th), -std::sin(th), 0, 3.0, std::sin(th), std::cos(th), 0, 4.0, 0, 0, 1, 0.0, 0, 0, 0, 1};
            pose = robotperception::scene_graph::MultiplySE3(pose, d);
            conf = 0.92; inl = 0.89; rms = 0.11;
            return true;
        }
        return false;
    });

    ASSERT_EQ(host.StartAsync(), PerceptionDaemonStatus::OK);
    zmq::context_t ctx(1);
    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 2500);
    req.connect(host.BoundRepEndpoint());

    const auto card = MakeValidCanaryCard("0.2.1", 1.15);
    ASSERT_EQ(SendPerc(req, "REGISTER_CANARY_MODEL", "r1", CardToRegPayload(card)).value("type", ""), "CANARY_MODEL_REGISTERED");
    ASSERT_EQ(SendPerc(req, "SET_CANARY_SHADOW_MODE", "b1", {{"enabled", true}, {"budget_ms", 120}}).value("type", ""), "CANARY_SHADOW_MODE_UPDATED");

    // Capture baseline Active pose with shadow OFF for bit-exact invariance comparison
    ASSERT_EQ(SendPerc(req, "SET_CANARY_SHADOW_MODE", "off0", {{"enabled", false}}).value("type", ""), "CANARY_SHADOW_MODE_UPDATED");
    const auto cloud = GenerateSyntheticFilletScan(35.0, 0.10, 48, 8, 0xB22BEEFULL);
    nlohmann::json cloud_j = nlohmann::json::array();
    for (const auto& pt : cloud) cloud_j.push_back({pt[0], pt[1], pt[2]});
    const auto ref_seam = SendPerc(req, "SCAN_EXTRACT_SEAM", "ref", {{"points_wp_mm", cloud_j}})["payload"]["seam_proposal"];
    ASSERT_EQ(SendPerc(req, "SET_CANARY_SHADOW_MODE", "on1", {{"enabled", true}, {"budget_ms", 120}}).value("type", ""), "CANARY_SHADOW_MODE_UPDATED");

    // 1) Slow 650 ms canary timeout: Active MUST finish far below 500 ms and match baseline bit-exact!
    fault_mode.store(1, std::memory_order_release);
    const auto t0 = std::chrono::steady_clock::now();
    const auto r_slow = SendPerc(req, "SCAN_EXTRACT_SEAM", "iso-slow", {{"points_wp_mm", cloud_j}});
    const double slow_active_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    ASSERT_EQ(r_slow.value("type", ""), "SEAM_PROPOSAL");
    EXPECT_LT(slow_active_ms, 250.0);  // << 500 ms even while canary sleeps 650 ms!
    EXPECT_EQ(r_slow["payload"]["seam_proposal"]["seam_points_wp_mm"], ref_seam["seam_points_wp_mm"]);
    ASSERT_TRUE(host.DrainShadowCanary(2000u));
    EXPECT_GE(host.ShadowStats().timeout_count, 1ULL);

    // 2) Canary throws exception -> Active unaffected & failure recorded
    fault_mode.store(2, std::memory_order_release);
    const auto r_crash = SendPerc(req, "SCAN_EXTRACT_SEAM", "iso-crash", {{"points_wp_mm", cloud_j}});
    ASSERT_EQ(r_crash.value("type", ""), "SEAM_PROPOSAL");
    EXPECT_EQ(r_crash["payload"]["seam_proposal"]["seam_points_wp_mm"], ref_seam["seam_points_wp_mm"]);
    ASSERT_TRUE(host.DrainShadowCanary(1000u));
    EXPECT_GE(host.ShadowStats().failure_count, 1ULL);

    // 3) Canary produces NaN pose -> rejected fail-closed in shadow, Active unaffected
    fault_mode.store(3, std::memory_order_release);
    const auto r_nan = SendPerc(req, "SCAN_EXTRACT_SEAM", "iso-nan", {{"points_wp_mm", cloud_j}});
    ASSERT_EQ(r_nan.value("type", ""), "SEAM_PROPOSAL");
    EXPECT_EQ(r_nan["payload"]["seam_proposal"]["seam_points_wp_mm"], ref_seam["seam_points_wp_mm"]);
    ASSERT_TRUE(host.DrainShadowCanary(1000u));
    EXPECT_GE(host.ShadowStats().failure_count, 2ULL);

    // 4) Known delta (+3mm X, +4mm Y, +2deg yaw) -> exact delta_mm=5.0, delta_deg=2.0 in D9
    fault_mode.store(4, std::memory_order_release);
    const auto r_ok = SendPerc(req, "SCAN_EXTRACT_SEAM", "iso-ok", {{"points_wp_mm", cloud_j}});
    ASSERT_EQ(r_ok.value("type", ""), "SEAM_PROPOSAL");
    ASSERT_TRUE(host.DrainShadowCanary(1000u));

    const auto rows = ReadD9Lines(cfg.data_dir);
    bool found_exact_delta = false, found_timeout = false, found_exception = false;
    uint64_t last_ts = 0;
    for (const auto& row : rows) {
        const uint64_t ts = row.value("ts_ns", 0ULL);
        EXPECT_GT(ts, last_ts);
        last_ts = ts;
        if (row.value("role", "") == "shadow_canary") {
            if (row.value("canary_status", "") == "TIMEOUT_BUDGET_EXCEEDED") found_timeout = true;
            if (row.value("canary_status", "") == "EXCEPTION") found_exception = true;
            if (row.value("canary_status", "") == "OK" && std::fabs(row.value("delta_mm", 0.0) - 5.0) < 1.0e-6 &&
                std::fabs(row.value("delta_deg", 0.0) - 2.0) < 1.0e-5) found_exact_delta = true;
        }
    }
    EXPECT_TRUE(found_timeout);
    EXPECT_TRUE(found_exception);
    EXPECT_TRUE(found_exact_delta);

    req.close();
    ASSERT_EQ(host.Stop(), PerceptionDaemonStatus::OK);
}

TEST(ShadowCanaryTest, RegressionConcurrentD9MonotonicityLaserInlierRatioAndCollinearSeamFrame) {
    const auto scratch = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) /
                         ("b22u1_reg_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    PerceptionDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.data_dir = scratch / "d9";
    PerceptionDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), PerceptionDaemonStatus::OK);

    zmq::context_t ctx(1);
    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 2500);
    req.connect(host.BoundRepEndpoint());

    // 1. Wire symmetry: GET_CANARY_SHADOW_STATE exposes both "enabled" and "shadow_canary_enabled"
    const auto st0 = SendPerc(req, "GET_CANARY_SHADOW_STATE", "rs0");
    ASSERT_EQ(st0.value("type", ""), "CANARY_SHADOW_STATE");
    EXPECT_TRUE(st0["payload"].value("enabled", false));
    EXPECT_TRUE(st0["payload"].value("shadow_canary_enabled", false));

    // 2. Laser preset SCAN_EXTRACT_SEAM populates inlier_ratio > 0.7 (Bug P3)
    const auto lp_laser = SendPerc(req, "SCAN_EXTRACT_SEAM", "ls1", {{"fixture_preset", "laser_v_groove"}, {"seam_length_mm", 30.0}});
    ASSERT_EQ(lp_laser.value("type", ""), "SEAM_PROPOSAL");
    EXPECT_GT(lp_laser["payload"]["seam_proposal"].value("inlier_ratio", 0.0), 0.70);

    // 3. Interleaved LOCATE_WORKPIECE_6D (async shadow canary) + INSPECT_WELD_BEAD + ANALYZE_CURVED_GROOVE -> 0 race, strictly monotonic D9 ts_ns (Bug P1)
    const auto card = MakeValidCanaryCard("0.2.2", 1.2);
    ASSERT_EQ(SendPerc(req, "REGISTER_CANARY_MODEL", "rreg", CardToRegPayload(card)).value("type", ""), "CANARY_MODEL_REGISTERED");
    for (int i = 0; i < 4; ++i) {
        ASSERT_EQ(SendPerc(req, "LOCATE_WORKPIECE_6D", "loc_c_" + std::to_string(i), {{"workpiece_frame_id", "workpiece"}}).value("type", ""), "WORKPIECE_POSE_PROPOSAL");
        ASSERT_EQ(SendPerc(req, "INSPECT_WELD_BEAD", "bead_c_" + std::to_string(i), {{"workpiece_frame_id", "workpiece"}, {"bead_preset", "iso5817_pass"}}).value("type", ""), "WELD_BEAD_INSPECTION");
        ASSERT_EQ(SendPerc(req, "ANALYZE_CURVED_GROOVE", "grv_c_" + std::to_string(i), {{"workpiece_frame_id", "workpiece"}}).value("type", ""), "CURVED_GROOVE_PROPOSAL");
    }
    ASSERT_TRUE(host.DrainShadowCanary(3000u));
    const auto rows = ReadD9Lines(cfg.data_dir);
    ASSERT_GE(rows.size(), 14u);
    uint64_t prev_ts = 0;
    for (const auto& r : rows) {
        const uint64_t ts = r.value("ts_ns", 0ULL);
        EXPECT_GT(ts, prev_ts);
        prev_ts = ts;
    }

    req.close();
    ASSERT_EQ(host.Stop(), PerceptionDaemonStatus::OK);

    // 4. Collinear seam tangent/normal == {0,1,0} produces valid orthonormal SE(3) in ShadowCanaryRunner (Bug P2)
    ShadowCanaryRunner runner;
    const auto d9_col = scratch / "d9_collinear";
    runner.SetTestHook([](const std::string&, const ModelCard&, std::array<double, 16>& pose, double& conf, double& inl, double& rms) {
        (void)pose; conf = 0.95; inl = 0.9; rms = 0.1; return true;
    });
    runner.Start(d9_col);
    ShadowSeamJob job{};
    job.epoch = runner.CurrentEpoch();
    job.scene_revision = 1;
    job.proposal_id = "col_1";
    job.workpiece_frame_id = "workpiece";
    job.active_card = card;
    job.canary_card = card;
    job.active_proposal.seam_points_wp_mm = {{0, 0, 0}, {0, 20, 0}};
    job.active_proposal.seam_tangent_wp = {0.0, 1.0, 0.0};
    job.active_proposal.surface_normal_wp = {0.0, 1.0, 0.0};
    ASSERT_TRUE(runner.SubmitSeam(job));
    ASSERT_TRUE(runner.DrainIdle(2000u));
    runner.Stop(100u);
    const auto col_rows = ReadD9Lines(d9_col);
    ASSERT_EQ(col_rows.size(), 1u);
    EXPECT_EQ(col_rows[0].value("canary_status", ""), "OK");
    EXPECT_NEAR(col_rows[0].value("delta_mm", -1.0), 0.0, 1.0e-9);
    EXPECT_NEAR(col_rows[0].value("delta_deg", -1.0), 0.0, 1.0e-6);
}

TEST(ShadowCanaryTest, RegressionStartupOrderingEmptyDataDirCadAndStaleEpochIsolation) {
    // 1. Immediate post-StartAsync access with empty data_dir: shadow_runner_ is already started before StartAsync returns,
    //    and EXTRACT_CAD_SEAMS with empty data_dir succeeds (AppendD9CadRecord consistent with AppendD9PredictionRecord).
    {
        PerceptionDaemonConfig cfg{};
        cfg.rep_endpoint = "tcp://127.0.0.1:0";
        cfg.data_dir.clear();
        PerceptionDaemonHost host(cfg);
        ASSERT_EQ(host.StartAsync(), PerceptionDaemonStatus::OK);
        zmq::context_t ctx(1);
        zmq::socket_t req(ctx, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 2500);
        req.connect(host.BoundRepEndpoint());
        const auto cad = SendPerc(req, "EXTRACT_CAD_SEAMS", "cad_nodir", {{"workpiece_frame_id", "workpiece"}, {"preset", "t_joint_double"}});
        ASSERT_EQ(cad.value("type", ""), "CAD_SEAM_PROPOSALS") << cad.dump();
        req.close();
        ASSERT_EQ(host.Stop(), PerceptionDaemonStatus::OK);
    }

    // 2. Repeated immediate StartAsync -> REGISTER_CANARY_MODEL -> LOCATE_WORKPIECE_6D: 0 startup race / 0 dropped shadow jobs!
    const auto scratch = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) /
                         ("b22u1_fix2_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto card = MakeValidCanaryCard("0.2.3", 1.2);
    for (int iter = 0; iter < 3; ++iter) {
        PerceptionDaemonConfig cfg{};
        cfg.rep_endpoint = "tcp://127.0.0.1:0";
        cfg.data_dir = scratch / ("imm_" + std::to_string(iter));
        PerceptionDaemonHost host(cfg);
        ASSERT_EQ(host.StartAsync(), PerceptionDaemonStatus::OK);
        zmq::context_t ctx(1);
        zmq::socket_t req(ctx, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 2500);
        req.connect(host.BoundRepEndpoint());
        ASSERT_EQ(SendPerc(req, "REGISTER_CANARY_MODEL", "ir", CardToRegPayload(card)).value("type", ""), "CANARY_MODEL_REGISTERED");
        ASSERT_EQ(SendPerc(req, "LOCATE_WORKPIECE_6D", "il", {{"workpiece_frame_id", "workpiece"}}).value("type", ""), "WORKPIECE_POSE_PROPOSAL");
        ASSERT_TRUE(host.DrainShadowCanary(2500u));
        EXPECT_EQ(host.ShadowStats().completed_count, 1ULL);
        EXPECT_EQ(host.ShadowStats().dropped_count, 0ULL);
        req.close();
        ASSERT_EQ(host.Stop(), PerceptionDaemonStatus::OK);
    }

    // 3. Stale-epoch counter isolation: in-flight slow+failing job invalidated by BumpEpochAndDiscardPending MUST NOT
    //    increment timeout_count, failure_count, or completed_count!
    {
        ShadowCanaryRunner runner;
        const auto d9_stale = scratch / "d9_stale";
        std::atomic<bool> entered{false};
        runner.SetTestHook([&](const std::string&, const ModelCard&, std::array<double, 16>&, double&, double&, double&) {
            entered.store(true, std::memory_order_release);
            std::this_thread::sleep_for(std::chrono::milliseconds(80));
            return false;  // both over_budget (>20ms) and failed!
        });
        ASSERT_TRUE(runner.SetMode(true, 20u));
        runner.Start(d9_stale);
        ShadowSeamJob sj{};
        sj.epoch = runner.CurrentEpoch();
        sj.scene_revision = 1; sj.proposal_id = "stale_1"; sj.workpiece_frame_id = "workpiece";
        sj.active_card = card; sj.canary_card = card;
        sj.active_proposal.seam_points_wp_mm = {{0, 0, 0}, {20, 0, 0}};
        sj.active_proposal.seam_tangent_wp = {1, 0, 0};
        sj.active_proposal.surface_normal_wp = {0, 0, 1};
        ASSERT_TRUE(runner.SubmitSeam(sj));
        for (int w = 0; w < 200 && !entered.load(std::memory_order_acquire); ++w)
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        ASSERT_TRUE(entered.load(std::memory_order_acquire));
        runner.BumpEpochAndDiscardPending();
        ASSERT_TRUE(runner.DrainIdle(2000u));
        const auto st = runner.Stats();
        EXPECT_EQ(st.timeout_count, 0ULL);
        EXPECT_EQ(st.failure_count, 0ULL);
        EXPECT_EQ(st.completed_count, 0ULL);
        EXPECT_TRUE(ReadD9Lines(d9_stale).empty());
        runner.Stop(100u);
    }

    // 4. Non-UTF-8 metadata & unwritable D9 target inside noexcept ExecutePose6D/ExecuteSeam MUST NOT terminate worker!
    {
        ShadowCanaryRunner runner;
        const auto bad_dir = scratch / "d9_dir_file_blocker";
        std::filesystem::create_directories(scratch);
        { std::ofstream blocker(bad_dir, std::ios::binary | std::ios::trunc); blocker << "not_a_dir"; }
        runner.SetTestHook([](const std::string&, const ModelCard&, std::array<double, 16>& pose, double& conf, double& inl, double& rms) {
            (void)pose; conf = 0.91; inl = 0.88; rms = 0.15; return true;
        });
        runner.Start(bad_dir);
        ShadowPose6DJob pj{};
        pj.epoch = runner.CurrentEpoch();
        pj.scene_revision = 1;
        pj.proposal_id = std::string("bad_utf8_\xFF\xFE");
        pj.workpiece_frame_id = "workpiece";
        pj.active_card = card;
        pj.canary_card = card;
        ASSERT_TRUE(runner.SubmitPose6D(pj));
        ASSERT_TRUE(runner.DrainIdle(2000u));
        EXPECT_EQ(runner.Stats().completed_count, 0ULL);
        runner.Stop(100u);
    }
}

TEST(ShadowCanaryTest, V6U2aDefaultBudget120SessionIdAndHardTimeoutQueueIsolation) {
    const auto scratch = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) /
                         ("v6u2a_sh_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    PerceptionDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.data_dir = scratch / "d9";
    PerceptionDaemonHost host(cfg);

    // 1. Default budget_ms matches FlywheelIpcCoordinator & Studio (120 ms) (DP-08)
    EXPECT_EQ(host.ShadowStats().budget_ms, 120ULL);

    // 2. Hard-timeout queue isolation: slow job (600 ms) with budget=60 ms must NOT block subsequent fast job!
    host.SetShadowCanaryTestHook([](const std::string& pid, const ModelCard&, std::array<double, 16>& pose,
                                    double& conf, double& inl, double& rms) -> bool {
        (void)pose;
        if (pid.find("_1") != std::string::npos) {
            std::this_thread::sleep_for(std::chrono::milliseconds(600));
            return true;
        }
        conf = 0.96; inl = 0.93; rms = 0.09;
        return true;
    });

    ASSERT_EQ(host.StartAsync(), PerceptionDaemonStatus::OK);
    zmq::context_t ctx(1);
    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 2500);
    req.connect(host.BoundRepEndpoint());

    const auto card = MakeValidCanaryCard("0.3.0", 1.1);
    ASSERT_EQ(SendPerc(req, "REGISTER_CANARY_MODEL", "r1", CardToRegPayload(card)).value("type", ""), "CANARY_MODEL_REGISTERED");
    ASSERT_EQ(SendPerc(req, "SET_CANARY_SHADOW_MODE", "b1", {{"enabled", true}, {"budget_ms", 60}}).value("type", ""), "CANARY_SHADOW_MODE_UPDATED");

    // Invalid session_id fails closed
    EXPECT_EQ(SendPerc(req, "LOCATE_WORKPIECE_6D", "bad_s1", {{"workpiece_frame_id", "workpiece"}, {"session_id", "../escape"}}).value("type", ""), "ERROR");
    EXPECT_EQ(SendPerc(req, "LOCATE_WORKPIECE_6D", "bad_s2", {{"workpiece_frame_id", "workpiece"}, {"session_id", 12345}}).value("type", ""), "ERROR");

    // Submit slow job (proposal #1 -> prop_1 / wp6d_1) then immediately fast job (#2) with session_id
    const auto t0 = std::chrono::steady_clock::now();
    ASSERT_EQ(SendPerc(req, "LOCATE_WORKPIECE_6D", "loc_slow",
                       {{"workpiece_frame_id", "workpiece"}, {"session_id", "sess_v6u2a_01"}}).value("type", ""), "WORKPIECE_POSE_PROPOSAL");
    ASSERT_EQ(SendPerc(req, "SCAN_EXTRACT_SEAM", "sc_fast",
                       {{"fixture_preset", "fillet_clean"}, {"session_id", "sess_v6u2a_01"}}).value("type", ""), "SEAM_PROPOSAL");
    ASSERT_TRUE(host.DrainShadowCanary(2000u));
    const double elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    EXPECT_LT(elapsed_ms, 380.0);  // Fast job MUST finish without waiting for 600 ms slow job!
    EXPECT_GE(host.ShadowStats().timeout_count, 1ULL);
    EXPECT_GE(host.ShadowStats().completed_count, 2ULL);

    req.close();
    ASSERT_EQ(host.Stop(), PerceptionDaemonStatus::OK);

    // Verify persistent D9 stream wrote both active & shadow records tagged with session_id
    const auto rows = ReadD9Lines(cfg.data_dir);
    ASSERT_EQ(rows.size(), 4u);
    int sh_timeout = 0, sh_ok = 0;
    for (const auto& r : rows) {
        EXPECT_EQ(r.value("session_id", ""), "sess_v6u2a_01");
        if (r.value("role", "") == "shadow_canary") {
            if (r.value("canary_status", "") == "TIMEOUT_BUDGET_EXCEEDED") ++sh_timeout;
            if (r.value("canary_status", "") == "OK") ++sh_ok;
        }
    }
    EXPECT_EQ(sh_timeout, 1);
    EXPECT_EQ(sh_ok, 1);

    // 3. Backpressure saturation test: kMaxInFlight (4) wedged slow jobs -> subsequent job drops cleanly (0 unbounded threads)
    {
        ShadowCanaryRunner sat;
        ASSERT_TRUE(sat.SetMode(true, 15u));
        sat.SetTestHook([](const std::string&, const ModelCard&, std::array<double, 16>&, double&, double&, double&) {
            std::this_thread::sleep_for(std::chrono::milliseconds(350));
            return true;
        });
        sat.Start(scratch / "d9_sat");
        for (int i = 0; i < 6; ++i) {
            ShadowSeamJob sj{};
            sj.epoch = sat.CurrentEpoch(); sj.scene_revision = 1;
            sj.proposal_id = "sat_" + std::to_string(i); sj.workpiece_frame_id = "workpiece";
            sj.session_id = "sess_sat"; sj.active_card = card; sj.canary_card = card;
            sj.active_proposal.seam_points_wp_mm = {{0, 0, 0}, {20, 0, 0}};
            sj.active_proposal.seam_tangent_wp = {1, 0, 0}; sj.active_proposal.surface_normal_wp = {0, 0, 1};
            (void)sat.SubmitSeam(sj);
            std::this_thread::sleep_for(std::chrono::milliseconds(22));
        }
        ASSERT_TRUE(sat.DrainIdle(1500u));
        EXPECT_GE(sat.Stats().timeout_count, 4ULL);
        EXPECT_GE(sat.Stats().dropped_count, 1ULL);
        sat.Stop(100u);
    }
}
