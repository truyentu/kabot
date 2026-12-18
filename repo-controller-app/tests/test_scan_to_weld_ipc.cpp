#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <random>
#include <thread>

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
std::array<double, 6> MakePivotSample(const robotcore::config::RobotPackage& pkg, const std::array<double, 3>& tcp,
                                      const std::array<double, 3>& piv, double r, double p, double y, const std::array<double, 6>& seed) {
    const double cr = std::cos(r * 0.5), sr = std::sin(r * 0.5), cp = std::cos(p * 0.5), sp = std::sin(p * 0.5), cy = std::cos(y * 0.5), sy = std::sin(y * 0.5);
    robotcore::kinematics::FkTransform tgt{};
    if (!robotcore::kinematics::PoseToFkTransform(piv[0], piv[1], piv[2], cy * cp * cr + sy * sp * sr, cy * cp * sr - sy * sp * cr, cy * sp * cr + sy * cp * sr, sy * cp * cr - cy * sp * sr, tgt)) std::abort();
    robotcore::kinematics::PieperIkSolutionSet ik{};
    if (robotcore::kinematics::SolvePieperIk6(pkg.kinematics, tgt, tcp, {0, 0, 0}, ik, &seed) != robotcore::kinematics::PieperIkStatus::OK || ik.count == 0) std::abort();
    robotcore::kinematics::PieperIkSolution sol{};
    if (robotcore::kinematics::SelectNearestPieperSolution(ik, seed, sol) != robotcore::kinematics::PieperIkStatus::OK) std::abort();
    return sol.q;
}
}  // namespace

TEST(ScanToWeldIpcR3Test, UnitCalibrationScanCollisionPostAcceptGuardsAndCrashIsolation) {
    const auto scratch = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                         ("u4_scan_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto jobs_dir = scratch / "jobs", tools_dir = scratch / "tools", data_dir = scratch / "data";
    std::filesystem::create_directories(jobs_dir); std::filesystem::create_directories(tools_dir);

    zmq::context_t ctx(1);
    zmq::socket_t perc_rep(ctx, zmq::socket_type::rep);
    perc_rep.set(zmq::sockopt::linger, 0); perc_rep.bind("tcp://127.0.0.1:0");
    const std::string perc_ep = perc_rep.get(zmq::sockopt::last_endpoint);

    std::atomic<bool> stop_perc{false}, hang_perc{false}, forge_accepted{false};
    nlohmann::json mock_world = nlohmann::json::object();
    uint64_t prop_seq = 0;
    std::thread perc_thr([&]() {
        while (!stop_perc.load(std::memory_order_acquire)) {
            zmq::pollitem_t item{perc_rep.handle(), 0, ZMQ_POLLIN, 0};
            zmq::poll(&item, 1, std::chrono::milliseconds(5));
            if ((item.revents & ZMQ_POLLIN) == 0) continue;
            zmq::message_t msg;
            if (!perc_rep.recv(msg, zmq::recv_flags::dontwait)) continue;
            if (hang_perc.load(std::memory_order_acquire)) {
                for (int i = 0; i < 60 && !stop_perc.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
                if (stop_perc.load()) break;
            }
            const auto req = nlohmann::json::parse(msg.to_string(), nullptr, false);
            const std::string cid = req.value("correlation_id", ""), t = req.value("type", "");
            nlohmann::json reply;
            if (t == "SET_WORLD_SNAPSHOT") {
                mock_world = req["payload"]["world_snapshot"];
                reply = {{"schema_version", "perception-ipc/0.1"}, {"type", "WORLD_SNAPSHOT_ACK"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", {{"ok", true}, {"scene_revision", mock_world["scene_revision"]}}}};
            } else if (t == "SCAN_EXTRACT_SEAM") {
                const std::string wpf = req["payload"].value("workpiece_frame_id", "");
                std::array<double, 16> tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
                for (const auto& f : mock_world["frames"]) if (f.value("frame_id", "") == wpf) tf = f["transform_parent_to_frame"].get<std::array<double, 16>>();
                const double s2 = 0.7071067811865475;
                nlohmann::json sp = {
                    {"schema_version", "seam-proposal/0.1"}, {"proposal_id", "prop_" + std::to_string(++prop_seq)},
                    {"project_id", "p_u4"}, {"scan_asset_id", "s_u4"}, {"workpiece_frame_id", wpf}, {"seam_id", "sm_01"},
                    {"weld_side", "center"}, {"review_status", forge_accepted.load() ? "accepted" : "proposal"},
                    {"model_id", "ransac_fillet_v1"}, {"model_version", "0.1.0"}, {"ts_ns", 2000000000ULL + prop_seq},
                    {"scene_revision", mock_world["scene_revision"]}, {"scan_revision", prop_seq}, {"confidence", 0.91},
                    {"rms_residual_mm", 0.14}, {"inference_ms", 1.2}, {"units", {{"length", "mm"}, {"angle", "rad"}}},
                    {"T_base_workpiece", tf}, {"seam_points_wp_mm", {{0.0, 0.0, 0.0}, {18.0, 0.0, 0.0}}},
                    {"surface_normal_wp", {0.0, s2, s2}}, {"seam_tangent_wp", {1.0, 0.0, 0.0}}};
                reply = {{"schema_version", "perception-ipc/0.1"}, {"type", "SEAM_PROPOSAL"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", {{"ok", true}, {"seam_proposal", std::move(sp)}, {"world_snapshot", mock_world}}}};
            } else reply = {{"schema_version", "perception-ipc/0.1"}, {"type", "PONG"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", {{"ok", true}}}};
            perc_rep.send(zmq::buffer(reply.dump()), zmq::send_flags::none);
        }
    });
    struct ThrGuard { std::atomic<bool>& f; std::thread& t; ~ThrGuard() { f.store(true); if (t.joinable()) t.join(); } } tg{stop_perc, perc_thr};

    ControllerDaemonConfig cfg{};  // Default perception_timeout_ms = 220 (< 500 ms)
    cfg.rep_endpoint = "tcp://127.0.0.1:0"; cfg.pub_endpoint = "tcp://127.0.0.1:0"; cfg.perception_rep_endpoint = perc_ep;
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR; cfg.jobs_dir = jobs_dir; cfg.tools_dir = tools_dir;
    cfg.data_root = data_dir; cfg.session_id = "sess_e5u4"; cfg.cycle_sleep_us = 200;
    ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);

    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1;

    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "c-sel", ts, {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    EXPECT_EQ(SendIpc(req, "START_TCP_CALIBRATION", "c-unhomed", ts)["payload"].value("error_code", ""), "NOT_READY");
    ASSERT_EQ(SendIpc(req, "START_HOMING", "c-hm", ts).value("type", ""), "HOMING_STATE");
    for (int i = 0; i < 300 && !SendIpc(req, "GET_STATUS", "c-st", ts)["payload"].value("is_homed", false); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(15));
    const auto jp = SendIpc(req, "GET_JOINT_POSITIONS", "c-jp", ts)["payload"];
    const std::array<double, 3> home_xyz = jp["tcp_xyz_mm"].get<std::array<double, 3>>();
    const std::array<double, 6> home_q = jp["q_rad"].get<std::array<double, 6>>();

    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "c-au0", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    EXPECT_EQ(SendIpc(req, "START_TCP_CALIBRATION", "c-cal-auto", ts)["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "c-t10", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    EXPECT_EQ(SendIpc(req, "SCAN_START", "c-uncal", ts, {{"workpiece_frame_id", "workpiece"}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");

    robotcore::config::RobotPackage pkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/robot_package_e2_valid.yaml", pkg).ok);
    const std::array<double, 3> true_tcp{10.0, -5.0, 130.0};
    robotcore::kinematics::FkTransform fk_p{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, home_q, true_tcp, {0, 0, 0}, fk_p));
    const std::array<double, 3> piv{fk_p[3], fk_p[7], fk_p[11]};
    const double kPi = 3.14159265358979323846;
    const std::vector<std::array<double, 3>> angs{{0, kPi * 0.5, 0}, {0.4, kPi * 0.42, 0.3}, {-0.4, kPi * 0.58, -0.3}, {0.3, kPi * 0.64, -0.35}};
    ASSERT_EQ(SendIpc(req, "START_TCP_CALIBRATION", "c-tc-bad", ts, {{"tcp_id", "welding_torch"}}).value("type", ""), "TCP_CALIBRATION_STARTED");
    for (const auto& a : angs) ASSERT_EQ(SendIpc(req, "RECORD_CALIBRATION_POINT", "c-tpb", ts, {{"q_rad", MakePivotSample(pkg, true_tcp, piv, a[0], a[1], a[2], home_q)}}).value("type", ""), "CALIBRATION_POINT_RECORDED");
    EXPECT_EQ(SendIpc(req, "FINISH_CALIBRATION", "c-tf-bad", ts)["payload"].value("error_code", ""), "PREFLIGHT_FAILED");

    ASSERT_EQ(SendIpc(req, "START_TCP_CALIBRATION", "c-tc0", ts, {{"tcp_id", "torch_calib_u4"}}).value("type", ""), "TCP_CALIBRATION_STARTED");
    for (const auto& a : angs) ASSERT_EQ(SendIpc(req, "RECORD_CALIBRATION_POINT", "c-tcp", ts, {{"q_rad", MakePivotSample(pkg, true_tcp, piv, a[0], a[1], a[2], home_q)}}).value("type", ""), "CALIBRATION_POINT_RECORDED");
    const auto tcp_fin = SendIpc(req, "FINISH_CALIBRATION", "c-tcf", ts);
    ASSERT_EQ(tcp_fin.value("type", ""), "TCP_CALIBRATION_FINISHED");
    EXPECT_NEAR(tcp_fin["payload"]["tcp_xyz_mm"][2].get<double>(), true_tcp[2], 0.05);
    EXPECT_GE(SendIpc(req, "GET_TOOL_LIST", "c-gtl", ts)["payload"]["tools"].size(), 2u);

    // Base 3-pt calibration aligned with base axes (+X_wp = +X_base, +Y_wp = +Y_base)
    ASSERT_EQ(SendIpc(req, "START_BASE_CALIBRATION", "c-bc0", ts, {{"frame_id", "wp_scan_01"}}).value("type", ""), "BASE_CALIBRATION_STARTED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "c-bp1", ts, {{"point_base_mm", {home_xyz[0], home_xyz[1], home_xyz[2]}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "c-bp2", ts, {{"point_base_mm", {home_xyz[0] + 50.0, home_xyz[1], home_xyz[2]}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "c-bp3", ts, {{"point_base_mm", {home_xyz[0], home_xyz[1] + 50.0, home_xyz[2]}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "FINISH_BASE_CALIBRATION", "c-bcf", ts).value("type", ""), "BASE_CALIBRATION_FINISHED");
    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "c-rec", ts, {{"recipe_id", "mig_u4"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 40.0}, {"crater_wire_feed_mm_min", 4000.0}, {"crater_voltage_v", 18.0}, {"preflow_ms", 2.0}, {"crater_fill_ms", 2.0}, {"postflow_ms", 2.0}}).value("type", ""), "WELD_RECIPE_ACK");

    forge_accepted.store(true);
    EXPECT_EQ(SendIpc(req, "SCAN_START", "c-forged", ts, {{"workpiece_frame_id", "wp_scan_01"}}).value("type", ""), "ERROR");
    forge_accepted.store(false);
    const auto sc_blk = SendIpc(req, "SCAN_START", "c-sc-blk", ts, {{"workpiece_frame_id", "wp_scan_01"}, {"fixture_obstacles", nlohmann::json::array({{{"obstacle_id", "clamp_on_seam"}, {"frame_id", "wp_scan_01"}, {"kind", "fixture"}, {"center_mm", {9.0, 0.0, 0.0}}, {"half_extents_mm", {35.0, 35.0, 35.0}}, {"quat_wxyz", {1, 0, 0, 0}}}})}});
    ASSERT_EQ(sc_blk.value("type", ""), "SCAN_PROPOSAL_READY");
    EXPECT_EQ(SendIpc(req, "START_JOB", "c-premature", ts, {{"allow_t1_dry_run", true}}).value("type", ""), "ERROR");
    EXPECT_EQ(SendIpc(req, "REVIEW_SEAM_PROPOSAL", "c-rev-blk", ts, {{"proposal_id", sc_blk["payload"]["proposal_id"]}, {"decision", "accept"}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");

    const auto sc_rej = SendIpc(req, "SCAN_START", "c-sc-rej", ts, {{"workpiece_frame_id", "wp_scan_01"}});
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    EXPECT_EQ(SendIpc(req, "REVIEW_SEAM_PROPOSAL", "c-stale", ts, {{"proposal_id", sc_rej["payload"]["proposal_id"]}, {"decision", "accept"}, {"max_scene_age_ms", 5.0}})["payload"].value("error_code", ""), "PREFLIGHT_STALE");
    ASSERT_EQ(SendIpc(req, "REVIEW_SEAM_PROPOSAL", "c-rej", ts, {{"proposal_id", sc_rej["payload"]["proposal_id"]}, {"decision", "reject"}}).value("type", ""), "SEAM_PROPOSAL_REVIEWED");

    // Workpiece OBB + side clamp: straight pass CLEAR, +Y weave collides, post-accept jog invalidated, T1->AUTO COMPLETED
    const nlohmann::json wp_and_side_clamp = nlohmann::json::array({
        {{"obstacle_id", "wp_plate"}, {"frame_id", "wp_scan_01"}, {"kind", "workpiece"}, {"center_mm", {30.0, 1.4, 24.0}}, {"half_extents_mm", {4.0, 4.0, 4.0}}, {"quat_wxyz", {1, 0, 0, 0}}},
        {{"obstacle_id", "side_clamp"}, {"frame_id", "wp_scan_01"}, {"kind", "fixture"}, {"center_mm", {9.0, -35.0, 1.4}}, {"half_extents_mm", {4.0, 4.0, 4.0}}, {"quat_wxyz", {1, 0, 0, 0}}}});
    const auto sc_wv = SendIpc(req, "SCAN_START", "c-sc-wv", ts, {{"workpiece_frame_id", "wp_scan_01"}, {"fixture_obstacles", wp_and_side_clamp}});
    const auto rev_wv = SendIpc(req, "REVIEW_SEAM_PROPOSAL", "c-acc-wv", ts, {{"proposal_id", sc_wv["payload"].value("proposal_id", "")}, {"decision", "accept"}});
    ASSERT_EQ(rev_wv.value("type", ""), "SEAM_PROPOSAL_REVIEWED") << sc_wv.dump() << " | " << rev_wv.dump();
    const auto wv_col = SendIpc(req, "WEAVE_CONFIG", "c-wv-col", ts, {{"pattern", "TRIANGULAR"}, {"amplitude_mm", 11.0}, {"wavelength_mm", 18.0}, {"lateral_dir_base", {0.0, -1.0, 0.0}}});
    EXPECT_EQ(wv_col["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_EQ(wv_col["payload"].value("detail", ""), "collision:OBB_COLLISION:side_clamp");
    EXPECT_EQ(SendIpc(req, "GET_WELD_STATE", "c-wv-chk", ts)["payload"].value("weave_pattern", ""), "NONE");

    const auto sc_mov = SendIpc(req, "SCAN_START", "c-sc-mv", ts, {{"workpiece_frame_id", "wp_scan_01"}});
    ASSERT_EQ(SendIpc(req, "REVIEW_SEAM_PROPOSAL", "c-acc-mv", ts, {{"proposal_id", sc_mov["payload"]["proposal_id"]}, {"decision", "accept"}}).value("type", ""), "SEAM_PROPOSAL_REVIEWED");
    ASSERT_EQ(SendIpc(req, "JOG_JOINT", "c-jg1", ts, {{"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.10}}).value("type", ""), "JOG_JOINT_ACK");
    for (int i = 0; i < 100 && SendIpc(req, "GET_STATUS", "c-wjg", ts)["payload"].value("runner_state", "") != "IDLE"; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(15));
    EXPECT_EQ(SendIpc(req, "START_JOB", "c-run-moved", ts, {{"allow_t1_dry_run", true}})["payload"].value("error_code", ""), "PREFLIGHT_STALE");
    EXPECT_EQ(SendIpc(req, "GET_SCAN_STATE", "c-st-clr", ts)["payload"].value("review_status", ""), "none");

    // Close E5-DEBT-01: use faster valid recipe (220 mm/s <= 250 mm/s T1 cap) for final AUTO execution without relaxing any safety checks.
    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "c-rec-fast", ts, {{"recipe_id", "mig_u4_fast"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 220.0}, {"crater_wire_feed_mm_min", 4000.0}, {"crater_voltage_v", 18.0}, {"preflow_ms", 2.0}, {"crater_fill_ms", 2.0}, {"postflow_ms", 2.0}}).value("type", ""), "WELD_RECIPE_ACK");
    const auto sc_ok = SendIpc(req, "SCAN_START", "c-sc-ok", ts, {{"workpiece_frame_id", "wp_scan_01"}, {"fixture_obstacles", wp_and_side_clamp}});
    ASSERT_EQ(SendIpc(req, "REVIEW_SEAM_PROPOSAL", "c-acc-ok", ts, {{"proposal_id", sc_ok["payload"]["proposal_id"]}, {"decision", "accept"}}).value("type", ""), "SEAM_PROPOSAL_REVIEWED");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "c-auto", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "START_JOB", "c-run", ts, {{"allow_t1_dry_run", false}}).value("type", ""), "JOB_STARTED");
    for (int i = 0; i < 400 && SendIpc(req, "GET_STATUS", "c-wseg", ts)["payload"].value("current_segment", 0) < 2; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    ASSERT_EQ(SendIpc(req, "PAUSE_JOB", "c-pau", ts).value("type", ""), "JOB_PAUSED");
    for (int i = 0; i < 300 && SendIpc(req, "GET_STATUS", "c-wpau", ts)["payload"].value("job_state", "") != "PAUSED"; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    EXPECT_EQ(SendIpc(req, "START_JOB", "c-dup-run", ts, {{"allow_t1_dry_run", false}})["payload"].value("error_code", ""), "BUSY");
    ASSERT_EQ(SendIpc(req, "RESUME_JOB", "c-res", ts).value("type", ""), "JOB_RESUMED");
    for (int i = 0; i < 2000 && SendIpc(req, "GET_STATUS", "c-poll", ts)["payload"].value("job_state", "") != "COMPLETED"; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(15));
    EXPECT_EQ(SendIpc(req, "GET_STATUS", "c-done", ts)["payload"].value("job_state", ""), "COMPLETED");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "c-t1", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");

    // Property (200 random transitions) + Hang & Dead-Socket Isolation (< 500 ms, manual job preserved) + 400 True Fuzz + Timing
    std::mt19937_64 rng(0xE504F4ULL);
    for (int i = 0; i < 200; ++i) {
        switch (rng() % 5u) {
            case 0: (void)SendIpc(req, "SCAN_START", "pr", ts, {{"workpiece_frame_id", "wp_scan_01"}}); break;
            case 1: { const auto gs = SendIpc(req, "GET_SCAN_STATE", "pr", ts)["payload"]; if (gs.value("has_proposal", false)) (void)SendIpc(req, "REVIEW_SEAM_PROPOSAL", "pr", ts, {{"proposal_id", gs["proposal_id"]}, {"decision", "reject"}}); break; }
            case 2: { const bool hp = SendIpc(req, "GET_SCAN_STATE", "pr", ts)["payload"].value("has_proposal", false); const auto sj = SendIpc(req, "START_JOB", "pr", ts, {{"allow_t1_dry_run", true}}); if (hp) EXPECT_EQ(sj.value("type", ""), "ERROR"); break; }
            case 3: (void)SendIpc(req, "START_TCP_CALIBRATION", "pr", ts, {{"tcp_id", "tcp_prop"}}); break;
            default: (void)SendIpc(req, "RECORD_CALIBRATION_POINT", "pr", ts); break;
        }
        const auto gs = SendIpc(req, "GET_SCAN_STATE", "pr-chk", ts)["payload"];
        if (gs.value("has_proposal", false)) EXPECT_EQ(gs.value("review_status", ""), "proposal");
    }
    const auto gs_clean = SendIpc(req, "GET_SCAN_STATE", "pr-cl", ts)["payload"];
    if (gs_clean.value("has_proposal", false)) (void)SendIpc(req, "REVIEW_SEAM_PROPOSAL", "pr-cl2", ts, {{"proposal_id", gs_clean["proposal_id"]}, {"decision", "reject"}});

    ASSERT_EQ(SendIpc(req, "RECORD_WAYPOINT", "c-wp1", ts, {{"kind", "JOINT"}, {"speed_scale", 0.2}}).value("type", ""), "WAYPOINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "SAVE_TEACH_PATH", "c-sv", ts, {{"job_id", "manual_u4"}, {"clear_after_save", true}}).value("type", ""), "TEACH_PATH_SAVED");
    ASSERT_EQ(SendIpc(req, "LOAD_JOB", "c-ld", ts, {{"job_id", "manual_u4"}}).value("type", ""), "JOB_LOADED");
    hang_perc.store(true);
    const auto t0 = std::chrono::steady_clock::now();
    EXPECT_EQ(SendIpc(req, "SCAN_START", "c-hang", ts, {{"workpiece_frame_id", "wp_scan_01"}})["payload"].value("error_code", ""), "IO_ERROR");
    EXPECT_LT((std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count()), 500.0);
    stop_perc.store(true); if (perc_thr.joinable()) perc_thr.join(); perc_rep.close();
    const auto t1 = std::chrono::steady_clock::now();
    EXPECT_EQ(SendIpc(req, "SCAN_START", "c-dead", ts, {{"workpiece_frame_id", "wp_scan_01"}})["payload"].value("error_code", ""), "IO_ERROR");
    EXPECT_LT((std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count()), 500.0);
    EXPECT_EQ(SendIpc(req, "GET_STATUS", "c-man-ok", ts)["payload"].value("job_state", ""), "PREFLIGHT_OK");

    const char* cmds[] = {"START_BASE_CALIBRATION", "RECORD_CALIBRATION_POINT", "REVIEW_SEAM_PROPOSAL", "SCAN_START", "START_TCP_CALIBRATION"};
    for (int i = 0; i < 400; ++i) {
        std::string rstr(static_cast<std::size_t>(1 + (rng() % 24u)), 'x');
        for (char& ch : rstr) ch = static_cast<char>(0x20 + (rng() % 95u));
        const std::string raw = (i % 5 == 0) ? ("{\"schema_version\":\"ipc/1.0\",\"type\":\"SCAN_START\",\"correlation_id\":\"fz\",\"ts_ms\":1,\"payload\":{\"seam_length_mm\":NaN}}")
                              : nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", cmds[i % 5]}, {"correlation_id", "fz"}, {"ts_ms", ts++},
                                               {"payload", {{"tcp_id", "CON"}, {"max_rms_mm", -5.0}, {"frame_id", (i % 3 == 0) ? "CON" : rstr}, {"workpiece_frame_id", rstr}, {"q_rad", {1, "bad", 3}}, {"proposal_id", rstr}, {"decision", rstr}}}}.dump();
        EXPECT_EQ(SendRaw(req, raw).value("type", ""), "ERROR");
    }
    std::vector<double> rtt_us(200);
    for (std::size_t i = 0; i < rtt_us.size(); ++i) {
        const auto s0 = std::chrono::steady_clock::now();
        ASSERT_EQ(SendIpc(req, "GET_SCAN_STATE", "rtt", ts).value("type", ""), "SCAN_STATE");
        rtt_us[i] = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - s0).count();
    }
    std::sort(rtt_us.begin(), rtt_us.end());
    std::cout << "[E5U4_SCAN_RTT_US] p50=" << rtt_us[100] << " p99=" << rtt_us[198] << "\n";
    EXPECT_LT(rtt_us[198], 50000.0);

    req.close(); ASSERT_EQ(host.Stop(), DaemonStatus::OK);
    std::vector<OperatorEvent> d7; std::vector<UiEvent> d8;
    ASSERT_EQ(SessionEventLogger::ReadOperatorEventsJsonl(data_dir / "sessions" / "sess_e5u4" / "operator_events.jsonl", d7), LogStatus::OK);
    ASSERT_EQ(SessionEventLogger::ReadUiEventsJsonl(data_dir / "sessions" / "sess_e5u4" / "ui_events.jsonl", d8), LogStatus::OK);
    EXPECT_GT(d8.size(), 400u);
    bool saw_acc = false, saw_rej = false;
    for (const auto& ev : d7) { EXPECT_NE(ev.event, "weave_configured"); saw_acc |= (ev.event == "operator_accept"); saw_rej |= (ev.event == "operator_reject"); }
    EXPECT_TRUE(saw_acc && saw_rej);
}
