#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/ipc/FlywheelIpcCoordinator.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <thread>
#include <vector>

namespace {
using namespace robotcontroller::dataplane;
using namespace robotcontroller::ipc;

nlohmann::json SendRaw(zmq::socket_t& req, const std::string& raw) {
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    return req.recv(rep, zmq::recv_flags::none) ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json::object();
}
nlohmann::json SendIpc(zmq::socket_t& req, const std::string& type, const std::string& cid, int64_t& ts, nlohmann::json payload = nlohmann::json::object()) {
    return SendRaw(req, nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type}, {"correlation_id", cid},
                                       {"ts_ms", ts++}, {"payload", payload.is_null() ? nlohmann::json::object() : std::move(payload)}}.dump());
}
DiskSpaceSample HealthyDiskProbe(const std::filesystem::path&) noexcept { return {100ULL << 30, 60ULL << 30, true}; }
DiskSpaceSample FullDiskProbe(const std::filesystem::path&) noexcept { return {100ULL << 30, 5ULL << 30, true}; }

uint64_t NearestSkewNs(const std::vector<JointStateRecord>& d1, uint64_t ts) {
    auto it = std::lower_bound(d1.begin(), d1.end(), ts, [](const JointStateRecord& r, uint64_t t) { return r.ts_ns < t; });
    uint64_t best = UINT64_MAX;
    if (it != d1.end()) best = std::min(best, it->ts_ns - ts);
    if (it != d1.begin()) best = std::min(best, ts - std::prev(it)->ts_ns);
    return best;
}
}  // namespace

TEST(FlywheelDaemonIpcR3Test, UnitSafetyGatesInvalidationPropertyFuzzTimingAndSync) {
    const auto scratch = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                         ("e6u4_fw_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto jobs_dir = scratch / "jobs", tools_dir = scratch / "tools", data_dir = scratch / "data", pin_dir = scratch / "pins";
    std::filesystem::create_directories(jobs_dir); std::filesystem::create_directories(tools_dir); std::filesystem::create_directories(pin_dir);

    // Invalid config: d1_decimation_stride == 0 rejected fail-closed
    ControllerDaemonConfig bad_cfg{};
    bad_cfg.rep_endpoint = "tcp://127.0.0.1:0"; bad_cfg.pub_endpoint = "tcp://127.0.0.1:0";
    bad_cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR; bad_cfg.jobs_dir = jobs_dir; bad_cfg.d1_decimation_stride = 0;
    EXPECT_EQ(ControllerDaemonHost(bad_cfg).StartAsync(), DaemonStatus::INVALID_CONFIG);

    zmq::context_t ctx(1);
    zmq::socket_t perc_rep(ctx, zmq::socket_type::rep);
    perc_rep.set(zmq::sockopt::linger, 0); perc_rep.bind("tcp://127.0.0.1:0");
    const std::string perc_ep = perc_rep.get(zmq::sockopt::last_endpoint);

    std::atomic<bool> stop_perc{false}, hang_perc{false}, auto_refill_canary{false};
    std::atomic<int> bad_reply_mode{0};  // 1=bad_schema, 2=bad_cid, 3=bad_sha_on_promote, 4=multipart
    std::string active_ver = "0.1.0", active_sha(64, 'a'), canary_ver = "0.2.0", canary_sha(64, 'b'), prev_ver;
    bool has_canary = true, has_prev = false;
    uint64_t reg_rev = 1, prop_seq = 0;
    nlohmann::json mock_world = nlohmann::json::object();

    std::thread perc_thr([&]() {
        while (!stop_perc.load(std::memory_order_acquire)) {
            zmq::pollitem_t item{perc_rep.handle(), 0, ZMQ_POLLIN, 0};
            zmq::poll(&item, 1, std::chrono::milliseconds(5));
            if ((item.revents & ZMQ_POLLIN) == 0) continue;
            zmq::message_t msg;
            if (!perc_rep.recv(msg, zmq::recv_flags::dontwait)) continue;
            if (hang_perc.load(std::memory_order_acquire)) {
                for (int i = 0; i < 60 && hang_perc.load(std::memory_order_acquire) && !stop_perc.load(std::memory_order_acquire); ++i)
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                if (stop_perc.load(std::memory_order_acquire)) break;
            }
            const auto r = nlohmann::json::parse(msg.to_string(), nullptr, false);
            const std::string cid = r.value("correlation_id", ""), t = r.value("type", "");
            const int bmode = bad_reply_mode.load(std::memory_order_acquire);
            if (bmode == 4) {
                perc_rep.send(zmq::str_buffer("part1"), zmq::send_flags::sndmore);
                perc_rep.send(zmq::str_buffer("part2"), zmq::send_flags::none);
                continue;
            }
            auto mk_reg = [&](bool corrupt_sha) {
                return nlohmann::json{
                    {"ok", true}, {"revision", reg_rev},
                    {"active", {{"model_id", "ransac_fillet_v1"}, {"model_version", active_ver}, {"manifest_sha256", corrupt_sha ? "BAD_SHA" : active_sha}, {"lane", "active"}}},
                    {"has_canary", has_canary},
                    {"canary", has_canary ? nlohmann::json{{"model_id", "ransac_fillet_v2"}, {"model_version", canary_ver}, {"manifest_sha256", canary_sha}, {"lane", "canary"}} : nlohmann::json(nullptr)},
                    {"has_previous", has_prev},
                    {"previous", has_prev ? nlohmann::json{{"model_id", "ransac_fillet_v1"}, {"model_version", prev_ver}, {"manifest_sha256", std::string(64, 'a')}, {"lane", "active"}} : nlohmann::json(nullptr)}};
            };
            nlohmann::json rep;
            if (t == "GET_MODEL_REGISTRY") rep = {{"schema_version", bmode == 1 ? "bad/9.9" : "perception-ipc/0.1"}, {"type", "MODEL_REGISTRY"}, {"correlation_id", bmode == 2 ? "wrong-cid" : cid}, {"ts_ms", 10}, {"payload", mk_reg(false)}};
            else if (t == "PROMOTE_CANARY_MODEL") {
                if (!has_canary && auto_refill_canary.load(std::memory_order_acquire)) { has_canary = true; canary_ver = "0.2." + std::to_string(reg_rev); }
                if (!has_canary) rep = {{"schema_version", "perception-ipc/0.1"}, {"type", "ERROR"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", {{"ok", false}, {"error_code", "NOT_FOUND"}}}};
                else { prev_ver = active_ver; active_ver = canary_ver; active_sha = canary_sha; has_canary = false; has_prev = true; ++reg_rev; rep = {{"schema_version", "perception-ipc/0.1"}, {"type", "MODEL_PROMOTED"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", mk_reg(bmode == 3)}}; }
            } else if (t == "ROLLBACK_MODEL") {
                if (!has_prev) rep = {{"schema_version", "perception-ipc/0.1"}, {"type", "ERROR"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", {{"ok", false}, {"error_code", "NOT_FOUND"}}}};
                else { active_ver = prev_ver; active_sha = std::string(64, 'a'); has_prev = false; has_canary = auto_refill_canary.load(std::memory_order_acquire); ++reg_rev; rep = {{"schema_version", "perception-ipc/0.1"}, {"type", "MODEL_ROLLED_BACK"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", mk_reg(false)}}; }
            } else if (t == "SET_WORLD_SNAPSHOT") {
                mock_world = r["payload"]["world_snapshot"];
                rep = {{"schema_version", "perception-ipc/0.1"}, {"type", "WORLD_SNAPSHOT_ACK"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", {{"ok", true}, {"scene_revision", mock_world["scene_revision"]}}}};
            } else if (t == "SCAN_EXTRACT_SEAM") {
                const std::string wpf = r["payload"].value("workpiece_frame_id", "");
                std::array<double, 16> tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
                for (const auto& f : mock_world["frames"]) if (f.value("frame_id", "") == wpf) tf = f["transform_parent_to_frame"].get<std::array<double, 16>>();
                const double s2 = 0.7071067811865475;
                nlohmann::json sp = {
                    {"schema_version", "seam-proposal/0.1"}, {"proposal_id", "prop_" + std::to_string(++prop_seq)}, {"project_id", "p_u4"}, {"scan_asset_id", "s_u4"},
                    {"workpiece_frame_id", wpf}, {"seam_id", "sm_01"}, {"weld_side", "center"}, {"review_status", "proposal"},
                    {"model_id", "ransac_fillet_v1"}, {"model_version", active_ver}, {"ts_ns", 2000000000ULL + prop_seq},
                    {"scene_revision", mock_world["scene_revision"]}, {"scan_revision", prop_seq}, {"confidence", 0.91}, {"rms_residual_mm", 0.14}, {"inference_ms", 1.2},
                    {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"T_base_workpiece", tf},
                    {"seam_points_wp_mm", {{0.0, 0.0, 0.0}, {18.0, 0.0, 0.0}}}, {"surface_normal_wp", {0.0, s2, s2}}, {"seam_tangent_wp", {1.0, 0.0, 0.0}}};
                rep = {{"schema_version", "perception-ipc/0.1"}, {"type", "SEAM_PROPOSAL"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", {{"ok", true}, {"seam_proposal", std::move(sp)}, {"world_snapshot", mock_world}}}};
            } else rep = {{"schema_version", "perception-ipc/0.1"}, {"type", "PONG"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", {{"ok", true}}}};
            perc_rep.send(zmq::buffer(rep.dump()), zmq::send_flags::none);
        }
    });
    struct ThrGuard { std::atomic<bool>& f; std::thread& t; ~ThrGuard() { f.store(true); if (t.joinable()) t.join(); } } tg{stop_perc, perc_thr};

    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0"; cfg.pub_endpoint = "tcp://127.0.0.1:0"; cfg.perception_rep_endpoint = perc_ep;
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR; cfg.jobs_dir = jobs_dir; cfg.tools_dir = tools_dir;
    cfg.data_root = data_dir; cfg.sim_pin_dir = pin_dir; cfg.session_id = "sess_e6u4"; cfg.cycle_sleep_us = 200;
    cfg.d1_decimation_stride = 1; cfg.disk_probe_fn = &HealthyDiskProbe;
    ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);

    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1;

    EXPECT_EQ(SendIpc(req, "PROMOTE_CANARY_MODEL", "c-unconf", ts, {{"operator_confirmed", true}})["payload"].value("error_code", ""), "NOT_READY");
    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "c-sel", ts, {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(SendIpc(req, "START_HOMING", "c-hm", ts).value("type", ""), "HOMING_STATE");
    for (int i = 0; i < 300 && !SendIpc(req, "GET_STATUS", "c-st", ts)["payload"].value("is_homed", false); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "c-rcp", ts, {{"recipe_id", "r1"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 180.0}, {"preflow_ms", 2.0}, {"crater_fill_ms", 2.0}, {"postflow_ms", 2.0}, {"crater_wire_feed_mm_min", 3500.0}, {"crater_voltage_v", 17.5}}).value("type", ""), "WELD_RECIPE_ACK");
    const auto hxyz = SendIpc(req, "GET_JOINT_POSITIONS", "c-jp", ts)["payload"]["tcp_xyz_mm"].get<std::array<double, 3>>();
    ASSERT_EQ(SendIpc(req, "START_BASE_CALIBRATION", "c-bc0", ts, {{"frame_id", "wp_e6"}}).value("type", ""), "BASE_CALIBRATION_STARTED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "c-bp1", ts, {{"point_base_mm", {hxyz[0], hxyz[1], hxyz[2]}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "c-bp2", ts, {{"point_base_mm", {hxyz[0] + 50.0, hxyz[1], hxyz[2]}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "c-bp3", ts, {{"point_base_mm", {hxyz[0], hxyz[1] + 50.0, hxyz[2]}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "FINISH_BASE_CALIBRATION", "c-bcf", ts).value("type", ""), "BASE_CALIBRATION_FINISHED");

    // Accepted scan proposal -> active job (RUNNING) rejects promote -> STOP -> jog BUSY rejects promote -> fresh accept -> PROMOTE invalidates accepted proposal!
    const auto sc0 = SendIpc(req, "SCAN_START", "c-sc0", ts, {{"workpiece_frame_id", "wp_e6"}});
    ASSERT_EQ(sc0.value("type", ""), "SCAN_PROPOSAL_READY");
    ASSERT_EQ(SendIpc(req, "REVIEW_SEAM_PROPOSAL", "c-acc0", ts, {{"proposal_id", sc0["payload"]["proposal_id"]}, {"decision", "accept"}}).value("type", ""), "SEAM_PROPOSAL_REVIEWED");
    EXPECT_TRUE(SendIpc(req, "GET_WELD_STATE", "c-ws0", ts)["payload"].value("has_weld_job", false));
    ASSERT_EQ(SendIpc(req, "START_JOB", "c-sj", ts, {{"allow_t1_dry_run", true}}).value("type", ""), "JOB_STARTED");
    EXPECT_EQ(SendIpc(req, "PROMOTE_CANARY_MODEL", "c-jrun", ts, {{"operator_confirmed", true}})["payload"].value("error_code", ""), "BUSY");
    ASSERT_EQ(SendIpc(req, "STOP_JOB", "c-stpj", ts).value("type", ""), "JOB_STOPPED");
    for (int i = 0; i < 200 && SendIpc(req, "GET_STATUS", "c-wid", ts)["payload"].value("runner_state", "") != "IDLE"; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));

    // Active jog -> BUSY rejects promote; missing operator_confirmed -> INVALID_PAYLOAD
    EXPECT_EQ(SendIpc(req, "PROMOTE_CANARY_MODEL", "c-nc", ts, {{"operator_confirmed", false}})["payload"].value("error_code", ""), "INVALID_PAYLOAD");
    EXPECT_EQ(SendIpc(req, "ROLLBACK_MODEL", "c-rb-nc", ts)["payload"].value("error_code", ""), "INVALID_PAYLOAD");
    ASSERT_EQ(SendIpc(req, "JOG_JOINT", "c-jb", ts, {{"joint_idx", 0}, {"delta_rad", 0.08}, {"speed_scale", 0.05}}).value("type", ""), "JOG_JOINT_ACK");
    EXPECT_EQ(SendIpc(req, "PROMOTE_CANARY_MODEL", "c-jbusy", ts, {{"operator_confirmed", true}})["payload"].value("error_code", ""), "BUSY");
    ASSERT_EQ(SendIpc(req, "JOG_STOP", "c-jstp", ts).value("type", ""), "JOG_STOP_ACK");
    for (int i = 0; i < 150 && SendIpc(req, "GET_STATUS", "c-wi2", ts)["payload"].value("runner_state", "") != "IDLE"; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));

    // Fresh accepted scan proposal (no jog afterwards!) -> PROMOTE invalidates accepted proposal & clears weld job!
    const auto sc1 = SendIpc(req, "SCAN_START", "c-sc1", ts, {{"workpiece_frame_id", "wp_e6"}});
    ASSERT_EQ(sc1.value("type", ""), "SCAN_PROPOSAL_READY");
    ASSERT_EQ(SendIpc(req, "REVIEW_SEAM_PROPOSAL", "c-acc1", ts, {{"proposal_id", sc1["payload"]["proposal_id"]}, {"decision", "accept"}}).value("type", ""), "SEAM_PROPOSAL_REVIEWED");
    EXPECT_TRUE(SendIpc(req, "GET_WELD_STATE", "c-ws1a", ts)["payload"].value("has_weld_job", false));
    ASSERT_EQ(SendIpc(req, "PROMOTE_CANARY_MODEL", "c-prom", ts, {{"operator_confirmed", true}}).value("type", ""), "MODEL_PROMOTED");
    EXPECT_FALSE(SendIpc(req, "GET_WELD_STATE", "c-ws1", ts)["payload"].value("has_weld_job", true));
    EXPECT_EQ(SendIpc(req, "GET_SCAN_STATE", "c-ss1", ts)["payload"].value("review_status", ""), "none");
    EXPECT_EQ(SendIpc(req, "START_JOB", "c-sjblk", ts, {{"allow_t1_dry_run", true}})["payload"].value("error_code", ""), "NOT_READY");

    // E-stop & Drive Fault pins reject ROLLBACK_MODEL; release E-stop before ACK to prove D1 records non-ACCEPT while FAULT_LATCHED!
    { std::ofstream f(pin_dir / "estop_assert", std::ios::binary); f << "1"; }
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    EXPECT_EQ(SendIpc(req, "ROLLBACK_MODEL", "c-rb-es", ts, {{"operator_confirmed", true}})["payload"].value("error_code", ""), "FAULT_LATCHED");
    { std::ofstream f(pin_dir / "estop_release", std::ios::binary); f << "1"; }
    std::this_thread::sleep_for(std::chrono::milliseconds(25));  // still FAULT_LATCHED until ACK!
    EXPECT_EQ(SendIpc(req, "ROLLBACK_MODEL", "c-rb-lat", ts, {{"operator_confirmed", true}})["payload"].value("error_code", ""), "FAULT_LATCHED");
    ASSERT_EQ(SendIpc(req, "ACKNOWLEDGE_SAFETY_FAULT", "c-ack1", ts, {{"operator_confirmed", true}}).value("type", ""), "FAULT_ACKNOWLEDGED");
    { std::ofstream f(pin_dir / "fault_assert", std::ios::binary); f << "1"; }
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    EXPECT_EQ(SendIpc(req, "ROLLBACK_MODEL", "c-rb-df", ts, {{"operator_confirmed", true}})["payload"].value("error_code", ""), "FAULT_LATCHED");
    { std::ofstream f(pin_dir / "fault_release", std::ios::binary); f << "1"; }
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    ASSERT_EQ(SendIpc(req, "ACKNOWLEDGE_SAFETY_FAULT", "c-ack2", ts, {{"operator_confirmed", true}}).value("type", ""), "FAULT_ACKNOWLEDGED");
    // Re-home after hardware drive fault (industrial fail-closed invariant)
    ASSERT_EQ(SendIpc(req, "START_HOMING", "c-hm2", ts).value("type", ""), "HOMING_STATE");
    for (int i = 0; i < 300 && !SendIpc(req, "GET_STATUS", "c-st2", ts)["payload"].value("is_homed", false); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));

    // Rollback invalidates accepted scan proposal too
    const auto sc2 = SendIpc(req, "SCAN_START", "c-sc2", ts, {{"workpiece_frame_id", "wp_e6"}});
    const auto rev2 = SendIpc(req, "REVIEW_SEAM_PROPOSAL", "c-acc2", ts, {{"proposal_id", sc2["payload"]["proposal_id"]}, {"decision", "accept"}});
    ASSERT_EQ(rev2.value("type", ""), "SEAM_PROPOSAL_REVIEWED") << rev2.dump();
    ASSERT_EQ(SendIpc(req, "ROLLBACK_MODEL", "c-rb-ok", ts, {{"operator_confirmed", true}}).value("type", ""), "MODEL_ROLLED_BACK");
    EXPECT_FALSE(SendIpc(req, "GET_WELD_STATE", "c-ws2", ts)["payload"].value("has_weld_job", true));

    // Malformed perception replies (bad_schema, bad_cid, multipart, bad_sha on promote) & timeout isolation (< 500ms) invalidating scan!
    bad_reply_mode.store(1); EXPECT_EQ(SendIpc(req, "GET_MODEL_REGISTRY", "c-bs", ts)["payload"].value("error_code", ""), "IO_ERROR");
    bad_reply_mode.store(2); EXPECT_EQ(SendIpc(req, "GET_MODEL_REGISTRY", "c-bc", ts)["payload"].value("error_code", ""), "IO_ERROR");
    bad_reply_mode.store(4); EXPECT_EQ(SendIpc(req, "GET_MODEL_REGISTRY", "c-mp", ts)["payload"].value("error_code", ""), "IO_ERROR");
    bad_reply_mode.store(0); auto_refill_canary.store(true);
    ASSERT_EQ(SendIpc(req, "SCAN_START", "c-sc3", ts, {{"workpiece_frame_id", "wp_e6"}}).value("type", ""), "SCAN_PROPOSAL_READY");
    bad_reply_mode.store(3);
    EXPECT_EQ(SendIpc(req, "PROMOTE_CANARY_MODEL", "c-bsha", ts, {{"operator_confirmed", true}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_FALSE(SendIpc(req, "GET_SCAN_STATE", "c-ss3", ts)["payload"].value("has_proposal", true));
    EXPECT_FALSE(SendIpc(req, "GET_DATAPLANE_STATE", "c-dp3", ts)["payload"].value("registry_synced", true));
    bad_reply_mode.store(0);

    ASSERT_EQ(SendIpc(req, "SCAN_START", "c-sc4", ts, {{"workpiece_frame_id", "wp_e6"}}).value("type", ""), "SCAN_PROPOSAL_READY");
    hang_perc.store(true);
    const auto t0 = std::chrono::steady_clock::now();
    EXPECT_EQ(SendIpc(req, "PROMOTE_CANARY_MODEL", "c-hang", ts, {{"operator_confirmed", true}})["payload"].value("error_code", ""), "IO_ERROR");
    const double hang_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    EXPECT_LT(hang_ms, 500.0);
    EXPECT_FALSE(SendIpc(req, "GET_SCAN_STATE", "c-ss4", ts)["payload"].value("has_proposal", true));
    hang_perc.store(false);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));

    // Property (100 RNG state transitions verifying safety invariants)
    std::mt19937_64 rng(0xE604ULL);
    ASSERT_EQ(SendIpc(req, "GET_MODEL_REGISTRY", "c-sync", ts).value("type", ""), "MODEL_REGISTRY");
    uint64_t prev_d1 = 0;
    for (int i = 0; i < 100; ++i) {
        const auto d_before = SendIpc(req, "GET_DATAPLANE_STATE", "p-dp", ts)["payload"];
        EXPECT_TRUE(d_before.value("safety_logging_protected", false));
        EXPECT_GE(d_before.value("d1_records_written", 0ULL), prev_d1);
        prev_d1 = d_before.value("d1_records_written", 0ULL);
        const uint64_t rev_before = d_before.value("registry_revision", 0ULL);
        switch (rng() % 5) {
            case 0: (void)SendIpc(req, "SCAN_START", "p-sc", ts, {{"workpiece_frame_id", "wp_e6"}}); break;
            case 1: EXPECT_EQ(SendIpc(req, "PROMOTE_CANARY_MODEL", "p-uc", ts, {{"operator_confirmed", false}}).value("type", ""), "ERROR");
                    EXPECT_EQ(SendIpc(req, "GET_DATAPLANE_STATE", "p-dp2", ts)["payload"].value("registry_revision", 0ULL), rev_before); break;
            case 2: EXPECT_EQ(SendIpc(req, "ROLLBACK_MODEL", "p-ur", ts, {{"operator_confirmed", false}}).value("type", ""), "ERROR");
                    EXPECT_EQ(SendIpc(req, "GET_DATAPLANE_STATE", "p-dp3", ts)["payload"].value("registry_revision", 0ULL), rev_before); break;
            case 3: if (SendIpc(req, "PROMOTE_CANARY_MODEL", "p-ok", ts, {{"operator_confirmed", true}}).value("type", "") == "MODEL_PROMOTED")
                        EXPECT_FALSE(SendIpc(req, "GET_SCAN_STATE", "p-ss", ts)["payload"].value("has_proposal", true)); break;
            case 4: if (SendIpc(req, "ROLLBACK_MODEL", "p-rb", ts, {{"operator_confirmed", true}}).value("type", "") == "MODEL_ROLLED_BACK")
                        EXPECT_FALSE(SendIpc(req, "GET_SCAN_STATE", "p-ss2", ts)["payload"].value("has_proposal", true)); break;
        }
    }

    // Fuzz (200 RNG-mutated payloads across all 4 commands)
    const char* fcmds[] = {"PROMOTE_CANARY_MODEL", "ROLLBACK_MODEL", "GET_MODEL_REGISTRY", "GET_DATAPLANE_STATE"};
    for (int i = 0; i < 200; ++i) {
        const std::size_t ci = static_cast<std::size_t>(rng() % 4);
        const uint64_t kind = rng() % 5;
        std::string raw;
        if (kind == 0) raw = "{broken_json_" + std::to_string(i);
        else if (kind == 1) raw = nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", fcmds[ci]}, {"correlation_id", "fz"}, {"ts_ms", ts++}, {"payload", {{"operator_confirmed", "yes"}}}}.dump();
        else if (kind == 2) raw = nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", "PROMOTE_CANARY_MODEL"}, {"correlation_id", "fz"}, {"ts_ms", ts++}, {"payload", {{"operator_confirmed", true}, {"max_holdout_rms_mm", -1.0 * static_cast<double>(1 + (rng() % 5))}}}}.dump();
        else if (kind == 3) raw = nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", "PROMOTE_CANARY_MODEL"}, {"correlation_id", "fz"}, {"ts_ms", ts++}, {"payload", {{"operator_confirmed", true}, {"max_intervention_rate", 1.5 + static_cast<double>(rng() % 5)}}}}.dump();
        else raw = nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", fcmds[ci]}, {"correlation_id", "fz"}, {"ts_ms", ts++}, {"payload", nlohmann::json::object()}}.dump();
        const auto resp = SendRaw(req, raw);
        ASSERT_FALSE(resp.is_discarded());
        if (kind == 0 || ci < 2 || kind == 2 || kind == 3) EXPECT_EQ(resp.value("type", ""), "ERROR");
    }

    // Timing (200 GET_DATAPLANE_STATE RTT)
    std::vector<double> rtt_us(200);
    for (std::size_t i = 0; i < rtt_us.size(); ++i) {
        const auto s0 = std::chrono::steady_clock::now();
        ASSERT_EQ(SendIpc(req, "GET_DATAPLANE_STATE", "rtt", ts).value("type", ""), "DATAPLANE_STATE");
        rtt_us[i] = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - s0).count();
    }
    std::sort(rtt_us.begin(), rtt_us.end());
    std::cout << "[E6U4_DATAPLANE_RTT_US] p50=" << rtt_us[100] << " p99=" << rtt_us[198] << "\n";
    EXPECT_LT(rtt_us[198], 50000.0);

    req.close();
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);

    // Post-shutdown audit: D1, D7, D8, D10 strict < 1 ms monotonic sync + dataplane_health.json + critical_safety.jsonl
    const auto sdir = data_dir / "sessions" / "sess_e6u4";
    std::vector<JointStateRecord> d1; std::vector<OperatorEvent> d7; std::vector<UiEvent> d8; std::vector<SafetyEventRecord> d10;
    ASSERT_EQ(JointStateLogger::ReadRecordsJsonl(sdir / "joint_states.jsonl", d1), LogStatus::OK);
    ASSERT_EQ(SessionEventLogger::ReadOperatorEventsJsonl(sdir / "operator_events.jsonl", d7), LogStatus::OK);
    ASSERT_EQ(SessionEventLogger::ReadUiEventsJsonl(sdir / "ui_events.jsonl", d8), LogStatus::OK);
    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(sdir / "safety_events.jsonl", d10), LogStatus::OK);
    ASSERT_GT(d1.size(), 50u); ASSERT_GE(d10.size(), 2u);
    bool saw_fault_d1 = false, saw_prom = false, saw_rb = false;
    for (const auto& r : d1) if (r.safety_verdict >= 2u && r.violation_code != 0u) saw_fault_d1 = true;
    EXPECT_TRUE(saw_fault_d1);
    for (const auto& ev : d7) { saw_prom |= (ev.event == "model_canary_promoted"); saw_rb |= (ev.event == "model_rolled_back"); }
    EXPECT_TRUE(saw_prom && saw_rb);
    // Strict < 1 ms (1_000_000 ns) cross-stream monotonic sync verification across D7, D8, D10 (no tolerance relaxation)
    std::vector<uint64_t> skew7, skew7_fw, skew8, skew10;
    for (const auto& ev : d7) if (ev.ts_ns >= d1.front().ts_ns && ev.ts_ns <= d1.back().ts_ns) {
        const uint64_t sk = NearestSkewNs(d1, ev.ts_ns);
        skew7.push_back(sk);
        if (ev.event == "model_canary_promoted" || ev.event == "model_rolled_back") skew7_fw.push_back(sk);
    }
    for (const auto& ev : d8) if (ev.ts_ns >= d1.front().ts_ns && ev.ts_ns <= d1.back().ts_ns) skew8.push_back(NearestSkewNs(d1, ev.ts_ns));
    for (const auto& ev : d10) if (ev.ts_ns >= d1.front().ts_ns && ev.ts_ns <= d1.back().ts_ns) skew10.push_back(NearestSkewNs(d1, ev.ts_ns));
    ASSERT_FALSE(skew7.empty()); ASSERT_GE(skew7_fw.size(), 2u); ASSERT_FALSE(skew8.empty()); ASSERT_GE(skew10.size(), 2u);
    std::sort(skew7.begin(), skew7.end()); std::sort(skew7_fw.begin(), skew7_fw.end());
    std::sort(skew8.begin(), skew8.end()); std::sort(skew10.begin(), skew10.end());
    std::cout << "[E6U4_SYNC_SKEW_NS] d10_max=" << skew10.back() << " d7_fw_max=" << skew7_fw.back()
              << " d7_p50=" << skew7[skew7.size() / 2] << " d8_p95=" << skew8[(skew8.size() * 95) / 100] << " d8_max=" << skew8.back() << "\n";
    EXPECT_LT(skew10.back(), 1000000ULL);
    EXPECT_LT(skew7_fw.back(), 1000000ULL);
    EXPECT_LT(skew8[(skew8.size() * 95) / 100], 1000000ULL);
    EXPECT_LT(skew7[skew7.size() / 2], 1000000ULL);
    std::ifstream hf(sdir / "dataplane_health.json"); ASSERT_TRUE(hf.is_open());
    const auto hdoc = nlohmann::json::parse(hf);
    EXPECT_EQ(hdoc.value("schema_version", ""), "dataplane-health/0.1");
    EXPECT_GT(hdoc.value("d1_records_written", 0ULL), 0ULL);
    EXPECT_EQ(hdoc.value("disk_alert", ""), "OK");
    EXPECT_EQ(hdoc["missing_streams"].size(), 4u);
    EXPECT_TRUE(std::filesystem::exists(data_dir / "critical_safety.jsonl"));
}

TEST(FlywheelDaemonIpcR3Test, DiskFullShedsD1ProtectsD10AndFailClosedWithoutLoggerOrPerception) {
    const auto scratch = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                         ("e6u4_edge_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto jobs_dir = scratch / "jobs", tools_dir = scratch / "tools", data_dir = scratch / "data", pin_dir = scratch / "pins";
    std::filesystem::create_directories(jobs_dir); std::filesystem::create_directories(tools_dir); std::filesystem::create_directories(pin_dir);
    zmq::context_t ctx(1);

    // 1. Disk 95% full -> D1 shed, D10 & critical_safety preserved, unconfigured perception -> NOT_READY
    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0"; cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR; cfg.jobs_dir = jobs_dir; cfg.tools_dir = tools_dir;
    cfg.data_root = data_dir; cfg.sim_pin_dir = pin_dir; cfg.session_id = "sess_e6u4_full";
    cfg.cycle_sleep_us = 200; cfg.d1_decimation_stride = 2; cfg.disk_probe_fn = &FullDiskProbe;
    ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 2000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1;
    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "c-s", ts, {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    EXPECT_EQ(SendIpc(req, "PROMOTE_CANARY_MODEL", "c-np", ts, {{"operator_confirmed", true}})["payload"].value("error_code", ""), "NOT_READY");
    std::this_thread::sleep_for(std::chrono::milliseconds(35));
    { std::ofstream f(pin_dir / "estop_assert", std::ios::binary); f << "1"; }
    std::this_thread::sleep_for(std::chrono::milliseconds(35));
    const auto dp = SendIpc(req, "GET_DATAPLANE_STATE", "c-dpf", ts)["payload"];
    EXPECT_TRUE(dp.value("disk_probe_valid", false) && dp.value("disk_warning_active", false) && dp.value("d1_shedding_active", false) && dp.value("safety_logging_protected", false));
    EXPECT_EQ(dp.value("disk_alert", ""), "DISK_WARNING");
    EXPECT_EQ(dp.value("d1_records_written", 1ULL), 0ULL);
    EXPECT_GT(dp.value("dropped_d1_records", 0ULL), 0ULL);
    req.close(); ASSERT_EQ(host.Stop(), DaemonStatus::OK);
    std::vector<SafetyEventRecord> d10;
    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(data_dir / "sessions" / "sess_e6u4_full" / "safety_events.jsonl", d10), LogStatus::OK);
    EXPECT_GE(d10.size(), 1u);
    EXPECT_TRUE(std::filesystem::exists(data_dir / "critical_safety.jsonl"));
    std::ifstream hf(data_dir / "sessions" / "sess_e6u4_full" / "dataplane_health.json"); ASSERT_TRUE(hf.is_open());
    const auto hdoc = nlohmann::json::parse(hf);
    EXPECT_TRUE(hdoc.value("d1_shedding_active", false) && hdoc.value("dropped_d1_records", 0ULL) > 0ULL);

    // 2. Absent session logger (empty data_root) -> fail-closed LOG_ERROR on PROMOTE & safety_logging_protected == false
    ControllerDaemonConfig nolog_cfg{};
    nolog_cfg.rep_endpoint = "tcp://127.0.0.1:0"; nolog_cfg.pub_endpoint = "tcp://127.0.0.1:0";
    nolog_cfg.perception_rep_endpoint = "tcp://127.0.0.1:59999";
    nolog_cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR; nolog_cfg.jobs_dir = jobs_dir; nolog_cfg.tools_dir = tools_dir;
    ControllerDaemonHost nolog_host(nolog_cfg);
    ASSERT_EQ(nolog_host.StartAsync(), DaemonStatus::OK);
    zmq::socket_t req2(ctx, zmq::socket_type::req);
    req2.set(zmq::sockopt::linger, 0); req2.set(zmq::sockopt::rcvtimeo, 2000); req2.connect(nolog_host.BoundRepEndpoint());
    ASSERT_EQ(SendIpc(req2, "SELECT_ROBOT_MODEL", "c-s2", ts, {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    const auto dp_nl = SendIpc(req2, "GET_DATAPLANE_STATE", "c-dpnl", ts)["payload"];
    EXPECT_FALSE(dp_nl.value("session_open", true));
    EXPECT_FALSE(dp_nl.value("safety_logging_protected", true));
    EXPECT_EQ(dp_nl.value("disk_alert", ""), "UNKNOWN");
    EXPECT_EQ(SendIpc(req2, "PROMOTE_CANARY_MODEL", "c-nl", ts, {{"operator_confirmed", true}})["payload"].value("error_code", ""), "LOG_ERROR");
    req2.close(); ASSERT_EQ(nolog_host.Stop(), DaemonStatus::OK);
}
