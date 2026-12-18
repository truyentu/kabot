#include "robotcontroller/dataplane/JointStateLogger.hpp"
#include "robotcontroller/dataplane/SessionEventLogger.hpp"
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {
using namespace robotcontroller::dataplane;
using namespace robotcontroller::ipc;

nlohmann::json SendIpc(zmq::socket_t& req, const std::string& type, const std::string& cid,
                       int64_t& ts, nlohmann::json pl = nlohmann::json::object()) {
    const std::string raw = nlohmann::json{
        {"schema_version", "ipc/1.0"}, {"type", type}, {"correlation_id", cid},
        {"ts_ms", ts++}, {"payload", std::move(pl)}}.dump();
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    if (!req.recv(rep, zmq::recv_flags::none)) return nlohmann::json::object();
    return nlohmann::json::parse(rep.to_string(), nullptr, false);
}

struct MockPercServer {
    zmq::context_t ctx{1};
    zmq::socket_t rep{ctx, zmq::socket_type::rep};
    std::string endpoint;
    std::atomic<bool> stop{false};
    std::mutex mtx;
    std::vector<nlohmann::json> captured_reqs;
    nlohmann::json last_world_doc = nlohmann::json::object();
    nlohmann::json last_world_tf = {1, 0, 0, 520, 0, 1, 0, 0, 0, 0, 1, 220, 0, 0, 0, 1};
    std::thread thr;

    void Start() {
        rep.set(zmq::sockopt::linger, 0);
        rep.bind("tcp://127.0.0.1:0");
        endpoint = rep.get(zmq::sockopt::last_endpoint);
        thr = std::thread([this]() {
            while (!stop.load(std::memory_order_acquire)) {
                zmq::pollitem_t item{rep.handle(), 0, ZMQ_POLLIN, 0};
                zmq::poll(&item, 1, std::chrono::milliseconds(5));
                if ((item.revents & ZMQ_POLLIN) == 0) continue;
                zmq::message_t msg;
                if (!rep.recv(msg, zmq::recv_flags::dontwait)) continue;
                const auto j = nlohmann::json::parse(msg.to_string(), nullptr, false);
                const std::string cid = j.value("correlation_id", "");
                const std::string type = j.value("type", "");
                {
                    std::lock_guard<std::mutex> lk(mtx);
                    captured_reqs.push_back(j);
                    if (type == "SET_WORLD_SNAPSHOT" && j.contains("payload") && j["payload"].contains("world_snapshot")) {
                        last_world_doc = j["payload"]["world_snapshot"];
                        for (const auto& f : last_world_doc["frames"]) {
                            if (f.value("frame_id", "") == "wp_v6u2a") last_world_tf = f["transform_parent_to_frame"];
                        }
                    }
                }
                nlohmann::json resp;
                if (type == "SET_WORLD_SNAPSHOT") {
                    resp = {{"schema_version", "perception-ipc/0.1"}, {"type", "WORLD_SNAPSHOT_ACK"},
                            {"correlation_id", cid}, {"ts_ms", 1}, {"payload", {{"ok", true}, {"scene_revision", 1}}}};
                } else if (type == "SCAN_EXTRACT_SEAM") {
                    nlohmann::json tf, wdoc;
                    { std::lock_guard<std::mutex> lk(mtx); tf = last_world_tf; wdoc = last_world_doc; }
                    resp = {{"schema_version", "perception-ipc/0.1"}, {"type", "SEAM_PROPOSAL"},
                            {"correlation_id", cid}, {"ts_ms", 1},
                            {"payload", {{"ok", true},
                                         {"seam_proposal", {{"schema_version", "seam-proposal/0.1"}, {"review_status", "proposal"},
                                                            {"proposal_id", "prop_mock_1"}, {"project_id", "proj_scan"},
                                                            {"scan_asset_id", "scan_live"}, {"workpiece_frame_id", "wp_v6u2a"},
                                                            {"seam_id", "seam_01"}, {"model_id", "ransac_fillet_v1"},
                                                            {"model_version", "0.1.0"}, {"ts_ns", 1000000ULL},
                                                            {"scene_revision", 1ULL}, {"scan_revision", 1ULL},
                                                            {"confidence", 0.95}, {"rms_residual_mm", 0.12},
                                                            {"units", {{"length", "mm"}, {"angle", "rad"}}},
                                                            {"T_base_workpiece", tf},
                                                            {"surface_normal_wp", {0, 0, 1}}, {"seam_tangent_wp", {1, 0, 0}},
                                                            {"seam_points_wp_mm", {{0, 0, 0}, {30, 0, 0}}}}},
                                         {"world_snapshot", wdoc}}}};
                } else {
                    resp = {{"schema_version", "perception-ipc/0.1"}, {"type", "CANARY_MODEL_REGISTERED"},
                            {"correlation_id", cid}, {"ts_ms", 1},
                            {"payload", {{"ok", true}, {"revision", 1}, {"has_canary", true}, {"has_previous", false},
                                         {"active", {{"model_id", "ransac_fillet_v1"}, {"model_version", "0.1.0"},
                                                     {"manifest_sha256", std::string(64, 'a')}}},
                                         {"canary", {{"model_id", "canary_ok"}, {"model_version", "0.2.0"},
                                                     {"manifest_sha256", std::string(64, 'b')}}}}}};
                }
                const std::string out = resp.dump();
                rep.send(zmq::buffer(out), zmq::send_flags::none);
            }
        });
    }
    void Stop() {
        stop.store(true, std::memory_order_release);
        if (thr.joinable()) thr.join();
        rep.close();
    }
    ~MockPercServer() { Stop(); }
};
DiskSpaceSample HealthyDiskProbe(const std::filesystem::path&) noexcept {
    return {100ULL * 1024ULL * 1024ULL * 1024ULL, 80ULL * 1024ULL * 1024ULL * 1024ULL, true};
}
}  // namespace

TEST(V6U2aControllerParityTest, FlywheelRms2AndPipeVersionRejectAndSessionIdInjection) {
    const auto scratch = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                         ("v6u2a_ctrl_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto jobs_dir = scratch / "jobs", tools_dir = scratch / "tools", data_dir = scratch / "data", pin_dir = scratch / "pins";
    std::filesystem::create_directories(jobs_dir);
    std::filesystem::create_directories(tools_dir);
    std::filesystem::create_directories(pin_dir);

    MockPercServer perc;
    perc.Start();

    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR;
    cfg.jobs_dir = jobs_dir;
    cfg.tools_dir = tools_dir;
    cfg.data_root = data_dir;
    cfg.sim_pin_dir = pin_dir;
    cfg.session_id = "sess_v6u2a_ctrl";
    cfg.perception_rep_endpoint = perc.endpoint;
    cfg.perception_timeout_ms = 400u;
    cfg.disk_probe_fn = &HealthyDiskProbe;
    ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);

    zmq::context_t ctx(1);
    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0);
    req.set(zmq::sockopt::rcvtimeo, 2500);
    req.connect(host.BoundRepEndpoint());
    int64_t ts = 1;

    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "m1", ts, {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(SendIpc(req, "START_HOMING", "hm1", ts).value("type", ""), "HOMING_STATE");
    for (int i = 0; i < 300 && !SendIpc(req, "GET_STATUS", "st1", ts)["payload"].value("is_homed", false); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

    // 1. DP-09: holdout_rms_mm > 2.0 (e.g. 2.5, previously accepted <= 10.0) & '|' in version rejected fail-closed!
    const nlohmann::json base_can{
        {"operator_confirmed", true}, {"model_id", "canary_ok"}, {"model_version", "0.2.0"},
        {"manifest_sha256", std::string(64, 'b')}, {"validation_report_sha256", std::string(64, 'c')},
        {"safety_regression_passed", true}, {"holdout_rms_mm", 2.5}, {"holdout_intervention_rate", 0.05}};
    const auto r_rms = SendIpc(req, "REGISTER_CANARY_MODEL", "c_bad_rms", ts, base_can);
    EXPECT_EQ(r_rms.value("type", ""), "ERROR");
    EXPECT_EQ(r_rms["payload"].value("error_code", ""), "INVALID_PAYLOAD");

    auto bad_pipe = base_can;
    bad_pipe["holdout_rms_mm"] = 0.5;
    bad_pipe["model_version"] = "0.2|pipe";
    const auto r_pipe = SendIpc(req, "REGISTER_CANARY_MODEL", "c_bad_pipe", ts, bad_pipe);
    EXPECT_EQ(r_pipe.value("type", ""), "ERROR");
    EXPECT_EQ(r_pipe["payload"].value("error_code", ""), "INVALID_PAYLOAD");

    auto ok_can = base_can;
    ok_can["holdout_rms_mm"] = 1.95;
    EXPECT_EQ(SendIpc(req, "REGISTER_CANARY_MODEL", "c_ok", ts, ok_can).value("type", ""), "CANARY_MODEL_REGISTERED");

    // 2. DP-05: SCAN_START forwards open session_id to Perception RPC payload automatically
    const auto hxyz = SendIpc(req, "GET_JOINT_POSITIONS", "jp", ts)["payload"]["tcp_xyz_mm"].get<std::array<double, 3>>();
    ASSERT_EQ(SendIpc(req, "START_BASE_CALIBRATION", "bc0", ts, {{"frame_id", "wp_v6u2a"}}).value("type", ""), "BASE_CALIBRATION_STARTED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "bp1", ts, {{"point_base_mm", {hxyz[0], hxyz[1], hxyz[2]}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "bp2", ts, {{"point_base_mm", {hxyz[0] + 50.0, hxyz[1], hxyz[2]}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "bp3", ts, {{"point_base_mm", {hxyz[0], hxyz[1] + 50.0, hxyz[2]}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "FINISH_BASE_CALIBRATION", "bcf", ts).value("type", ""), "BASE_CALIBRATION_FINISHED");
    const auto r_scan = SendIpc(req, "SCAN_START", "sc1", ts, {{"workpiece_frame_id", "wp_v6u2a"}});
    ASSERT_EQ(r_scan.value("type", ""), "SCAN_PROPOSAL_READY") << r_scan.dump();

    req.close();
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
    perc.Stop();

    bool saw_scan_sid = false;
    {
        std::lock_guard<std::mutex> lk(perc.mtx);
        for (const auto& r : perc.captured_reqs) {
            if (r.value("type", "") == "SCAN_EXTRACT_SEAM") {
                EXPECT_EQ(r["payload"].value("session_id", ""), "sess_v6u2a_ctrl");
                saw_scan_sid = true;
            }
        }
    }
    EXPECT_TRUE(saw_scan_sid);
}

TEST(V6U2aControllerParityTest, SessionRetentionArchivesRotatedD1PartFilesAndPreservesSafety) {
    const auto scratch = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                         ("v6u2a_ret_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto data_root = scratch / "data";
    static uint64_t g_clk = 50000000000ULL;
    auto clk = []() noexcept -> uint64_t { return g_clk += 1000000ULL; };

    SessionEventLogger logger(data_root, clk);
    SessionConfig sc{};
    sc.session_id = "sess_rot_ret";
    sc.robot_package = "ma2010";
    sc.compute_wall_offset = false;
    ASSERT_EQ(logger.OpenSession(sc), LogStatus::OK);
    ASSERT_EQ(logger.LogSafetyEvent({0, "CRITICAL", "ESTOP", "HOLD_STOP", "reset", "c1", 1, -1, 0.0, 1.0}), LogStatus::OK);

    // Rotate D1 across 3 chunks (part 0, part001, part002) using small max_chunk_bytes
    DiskGuardConfig dcfg{};
    dcfg.max_chunk_bytes = 700ULL;
    dcfg.compact_ndof_encoding = true;
    JointStateLogger d1(logger.SessionDir(), dcfg, HealthyDiskProbe);
    for (uint32_t i = 0; i < 12u; ++i) {
        JointStateRecord rec{};
        rec.ts_ns = clk();
        rec.seq = i + 1u;
        rec.active_joints = 6u;
        rec.q11[0] = 0.01 * static_cast<double>(i);
        ASSERT_EQ(d1.AppendSample(rec), LogStatus::OK);
    }
    d1.Close();
    ASSERT_GE(d1.Health().d1_chunk_count, 3u);
    ASSERT_EQ(logger.CloseSession(), LogStatus::OK);

    RetentionPolicy pol{};
    pol.max_hot_sessions = 0u;
    RetentionReport rep{};
    ASSERT_EQ(logger.ApplyRetention(pol, clk(), rep), LogStatus::OK);

    const auto arch_dir = data_root / "cold_archive" / "sess_rot_ret";
    EXPECT_TRUE(std::filesystem::exists(arch_dir / "joint_states.jsonl"));
    EXPECT_TRUE(std::filesystem::exists(arch_dir / "joint_states.part001.jsonl"));
    EXPECT_TRUE(std::filesystem::exists(arch_dir / "joint_states.part002.jsonl"));
    EXPECT_FALSE(std::filesystem::exists(logger.SessionDir() / "joint_states.part001.jsonl"));
    EXPECT_FALSE(std::filesystem::exists(logger.SessionDir() / "joint_states.part002.jsonl"));
    // Safety logs MUST remain untouched!
    EXPECT_TRUE(std::filesystem::exists(logger.SessionDir() / "safety_events.jsonl"));
    EXPECT_TRUE(std::filesystem::exists(logger.CriticalSafetyLogPath()));
    EXPECT_GE(rep.preserved_safety_files, 2u);
    EXPECT_GE(rep.archived_files, 5u);  // op + ui + part0 + part001 + part002

    // Verify retention_manifest.jsonl explicitly recorded rotated part001 & part002 with safety_logs_untouched=true
    std::ifstream min(data_root / "cold_archive" / "retention_manifest.jsonl", std::ios::binary);
    ASSERT_TRUE(min.is_open());
    bool saw_p1 = false, saw_p2 = false;
    for (std::string line; std::getline(min, line);) {
        if (line.empty()) continue;
        const auto mj = nlohmann::json::parse(line);
        EXPECT_TRUE(mj.value("safety_logs_untouched", false));
        if (mj.value("archived_file", "") == "joint_states.part001.jsonl") saw_p1 = true;
        if (mj.value("archived_file", "") == "joint_states.part002.jsonl") saw_p2 = true;
    }
    EXPECT_TRUE(saw_p1);
    EXPECT_TRUE(saw_p2);
}
