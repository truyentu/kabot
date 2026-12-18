#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/planning/CollisionPreflightChecker.hpp"
#include <gtest/gtest.h>
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <thread>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace {
using namespace robotcontroller::dataplane;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;
using namespace robotcontroller::planning;
using namespace robotcontroller::welding;

std::atomic<uint64_t> g_u6_seq{1ULL};
std::filesystem::path MakeScratch(const char* tag) {
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
           ("b13u6_" + std::string(tag) + "_" + std::to_string(DefaultMonotonicNowNs()) + "_" + std::to_string(g_u6_seq.fetch_add(1ULL)));
}
nlohmann::json SendIpc(zmq::socket_t& req, const std::string& type, const std::string& cid, int64_t& ts, nlohmann::json payload = nlohmann::json::object()) {
    const std::string raw = nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type}, {"correlation_id", cid}, {"ts_ms", ts++}, {"payload", std::move(payload)}}.dump();
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    EXPECT_TRUE(req.recv(rep, zmq::recv_flags::none).has_value());
    return nlohmann::json::parse(rep.to_string(), nullptr, false);
}
#ifdef _WIN32
struct SubprocGuard {
    PROCESS_INFORMATION pi{}; bool started = false;
    ~SubprocGuard() {
        if (started) {
            if (WaitForSingleObject(pi.hProcess, 0) == WAIT_TIMEOUT) TerminateProcess(pi.hProcess, 99);
            CloseHandle(pi.hThread); CloseHandle(pi.hProcess);
        }
    }
};
bool SpawnWin32(const std::wstring& cmdline, SubprocGuard& out) {
    STARTUPINFOW si{}; si.cb = sizeof(si);
    std::vector<wchar_t> cmd(cmdline.begin(), cmdline.end()); cmd.push_back(L'\0');
    return CreateProcessW(nullptr, cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &out.pi) && (out.started = true);
}
#endif

nlohmann::json MakePoseJson(const std::array<double, 3>& p, const std::array<double, 4>& q_wxyz) {
    return {{"pos_mm", p}, {"quat_wxyz", q_wxyz}};
}

TEST(ContinuousWeldDaemonIpcR3, Unit_OutOfProcessSixWeavesPlanContinuousWeldCollisionD1D3SyncAndLaserScan) {
    const auto base = MakeScratch("oop"), jobs_dir = base / "jobs", tools_dir = base / "tools", data_dir = base / "data";
    std::filesystem::create_directories(jobs_dir); std::filesystem::create_directories(tools_dir);

    zmq::context_t ctx(1);
    zmq::socket_t perc_rep(ctx, zmq::socket_type::rep);
    perc_rep.set(zmq::sockopt::linger, 0); perc_rep.bind("tcp://127.0.0.1:0");
    const std::string perc_ep = perc_rep.get(zmq::sockopt::last_endpoint);
    std::atomic<bool> stop_perc{false}; std::string seen_preset, seen_jtype;
    nlohmann::json mock_world = nlohmann::json::object(); uint64_t pseq = 0;
    std::thread perc_thr([&]() {
        while (!stop_perc.load(std::memory_order_acquire)) {
            zmq::pollitem_t it{perc_rep.handle(), 0, ZMQ_POLLIN, 0};
            zmq::poll(&it, 1, std::chrono::milliseconds(5));
            if ((it.revents & ZMQ_POLLIN) == 0) continue;
            zmq::message_t msg; if (!perc_rep.recv(msg, zmq::recv_flags::dontwait)) continue;
            const auto rq = nlohmann::json::parse(msg.to_string(), nullptr, false);
            const std::string cid = rq.value("correlation_id", ""), t = rq.value("type", "");
            nlohmann::json rep;
            if (t == "SET_WORLD_SNAPSHOT") {
                mock_world = rq["payload"]["world_snapshot"];
                rep = {{"schema_version", "perception-ipc/0.1"}, {"type", "WORLD_SNAPSHOT_ACK"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", {{"ok", true}, {"scene_revision", mock_world["scene_revision"]}}}};
            } else if (t == "SCAN_EXTRACT_SEAM") {
                seen_preset = rq["payload"].value("fixture_preset", "");
                seen_jtype = rq["payload"].value("joint_type", "");
                const std::string wpf = rq["payload"].value("workpiece_frame_id", "");
                std::array<double, 16> tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
                for (const auto& f : mock_world["frames"]) if (f.value("frame_id", "") == wpf) tf = f["transform_parent_to_frame"].get<std::array<double, 16>>();
                nlohmann::json sp = {
                    {"schema_version", "seam-proposal/0.1"}, {"proposal_id", "prop_l_" + std::to_string(++pseq)},
                    {"project_id", "p_b13"}, {"scan_asset_id", "s_b13"}, {"workpiece_frame_id", wpf}, {"seam_id", "sm_v"},
                    {"weld_side", "center"}, {"review_status", "proposal"}, {"model_id", "laser_ransac_tracker_v1"},
                    {"model_version", "0.4.0"}, {"ts_ns", 3000000000ULL + pseq}, {"scene_revision", mock_world["scene_revision"]},
                    {"scan_revision", pseq}, {"confidence", 0.94}, {"rms_residual_mm", 0.06}, {"inference_ms", 0.4},
                    {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"T_base_workpiece", tf},
                    {"seam_points_wp_mm", {{0.0, 0.0, 0.0}, {16.0, 0.0, 0.0}}}, {"surface_normal_wp", {0.0, 0.0, 1.0}}, {"seam_tangent_wp", {1.0, 0.0, 0.0}}};
                rep = {{"schema_version", "perception-ipc/0.1"}, {"type", "SEAM_PROPOSAL"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", {{"ok", true}, {"seam_proposal", std::move(sp)}, {"world_snapshot", mock_world}}}};
            } else rep = {{"schema_version", "perception-ipc/0.1"}, {"type", "PONG"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", {{"ok", true}}}};
            perc_rep.send(zmq::buffer(rep.dump()), zmq::send_flags::none);
        }
    });
    struct ThrGuard { std::atomic<bool>& f; std::thread& t; ~ThrGuard() { f.store(true); if (t.joinable()) t.join(); } } tg{stop_perc, perc_thr};

#ifdef _WIN32
    const auto pins_dir = base / "pins", ready_file = base / "daemon_ready.json", stop_file = base / "daemon.stop";
    std::filesystem::create_directories(pins_dir);
    { std::ofstream(pins_dir / "sim_disk_probe", std::ios::binary) << "107374182400 53687091200\n"; }
    const std::wstring wperc(perc_ep.begin(), perc_ep.end());
    ASSERT_TRUE(SetEnvironmentVariableW(L"ROBOTCONTROLLER_PERCEPTION_REP", wperc.c_str()) != 0);
    struct EnvGuard { ~EnvGuard() { SetEnvironmentVariableW(L"ROBOTCONTROLLER_PERCEPTION_REP", nullptr); } } eg{};
    const std::wstring wcmd = L"\"" + std::filesystem::path(ROBOTCONTROLLER_DAEMON_EXE).wstring() +
        L"\" --rep tcp://127.0.0.1:0 --pub tcp://127.0.0.1:0" +
        L" --packages-dir \"" + std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR).wstring() +
        L"\" --initial-model robot_package_e2_valid --jobs-dir \"" + jobs_dir.wstring() + L"\" --tools-dir \"" + tools_dir.wstring() +
        L"\" --data-root \"" + data_dir.wstring() + L"\" --session-id sess_b13u6 --sim-pin-dir \"" + pins_dir.wstring() +
        L"\" --d1-decimation-stride 1 --cycle-sleep-us 200" +
        L" --ready-file \"" + ready_file.wstring() + L"\" --stop-file \"" + stop_file.wstring() + L"\"";
    SubprocGuard proc{}; ASSERT_TRUE(SpawnWin32(wcmd, proc));
    std::string rep_ep;
    for (int i = 0; i < 300 && rep_ep.empty(); ++i) {
        if (std::filesystem::exists(ready_file)) {
            std::ifstream in(ready_file, std::ios::binary); const auto ej = nlohmann::json::parse(in, nullptr, false);
            if (ej.is_object()) rep_ep = ej.value("rep_endpoint", "");
        }
        if (rep_ep.empty()) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_FALSE(rep_ep.empty());
#else
    ControllerDaemonConfig cfg{}; cfg.rep_endpoint = "tcp://127.0.0.1:0"; cfg.pub_endpoint = "tcp://127.0.0.1:0"; cfg.perception_rep_endpoint = perc_ep;
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR; cfg.initial_model_id = "robot_package_e2_valid"; cfg.jobs_dir = jobs_dir; cfg.tools_dir = tools_dir;
    cfg.data_root = data_dir; cfg.session_id = "sess_b13u6"; cfg.d1_decimation_stride = 1; cfg.cycle_sleep_us = 200;
    ControllerDaemonHost host(cfg); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK); const std::string rep_ep = host.BoundRepEndpoint();
#endif

    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 4000); req.connect(rep_ep);
    int64_t ts = 1;
    robotcore::config::RobotPackage pkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/robot_package_e2_valid.yaml", pkg).ok);

    ASSERT_TRUE(SendIpc(req, "GET_STATUS", "s0", ts)["payload"].value("configured", false));
    ASSERT_EQ(SendIpc(req, "START_HOMING", "hm", ts).value("type", ""), "HOMING_STATE");
    for (int i = 0; i < 300 && !SendIpc(req, "GET_STATUS", "st", ts)["payload"].value("is_homed", false); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(15));
    ASSERT_EQ(SendIpc(req, "RECORD_WAYPOINT", "rwp", ts, {{"kind", "CARTESIAN"}, {"speed_scale", 0.25}}).value("type", ""), "WAYPOINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "SAVE_TEACH_PATH", "stp", ts, {{"job_id", "seed_pose"}, {"clear_after_save", true}}).value("type", ""), "TEACH_PATH_SAVED");
    WaypointJob seed{}; ASSERT_EQ(JobManager::ReadJobFromFile(jobs_dir / "seed_pose.json", seed), JobStatus::OK);
    const auto hm = seed.waypoints.front().pos_mm; const auto hq = seed.waypoints.front().quat_wxyz;

    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "rec", ts, {{"recipe_id", "mig_b13"}, {"wire_feed_mm_min", 6200.0}, {"voltage_v", 21.0}, {"current_a", 180.0},
        {"travel_speed_mm_s", 40.0}, {"crater_wire_feed_mm_min", 3800.0}, {"crater_voltage_v", 17.5}, {"preflow_ms", 2.0}, {"crater_fill_ms", 4.0}, {"postflow_ms", 4.0}}).value("type", ""), "WELD_RECIPE_ACK");

    // 1. All 6 active WeavePatterns + figure8_ratio + negative bounds
    for (const char* pat : {"TRIANGULAR", "SINUSOIDAL", "LINEAR", "CIRCULAR", "FIGURE8", "CRESCENT", "NONE"}) {
        nlohmann::json wp{{"pattern", pat}, {"amplitude_mm", std::string(pat) == "NONE" ? 0.0 : 1.2}, {"wavelength_mm", 14.0}, {"lateral_dir_base", {1.0, 0.0, 0.0}}};
        if (std::string(pat) == "FIGURE8") wp["figure8_ratio"] = 0.65;
        const auto wack = SendIpc(req, "WEAVE_CONFIG", std::string("wv-") + pat, ts, wp);
        ASSERT_EQ(wack.value("type", ""), "WEAVE_ACK") << pat;
        const auto wst = SendIpc(req, "GET_WELD_STATE", "gws", ts)["payload"];
        EXPECT_EQ(wst.value("weave_pattern", ""), pat);
        if (std::string(pat) == "FIGURE8") EXPECT_NEAR(wst.value("weave_figure8_ratio", 0.0), 0.65, 1e-9);
    }
    EXPECT_EQ(SendIpc(req, "WEAVE_CONFIG", "wv-bad0", ts, {{"pattern", "FIGURE8"}, {"amplitude_mm", 1.2}, {"wavelength_mm", 14.0}, {"figure8_ratio", 0.0}}).value("type", ""), "ERROR");
    EXPECT_EQ(SendIpc(req, "WEAVE_CONFIG", "wv-bad2", ts, {{"pattern", "FIGURE8"}, {"amplitude_mm", 1.2}, {"wavelength_mm", 14.0}, {"figure8_ratio", 1.5}}).value("type", ""), "ERROR");

    // 2. PLAN_CONTINUOUS_WELD_JOB: psi != 0 spin-switch, fixture OBB block, workpiece proximity CLEAR + weave OBB rollback
    robotcore::kinematics::FkTransform fk_e{};
    const std::array<double, 6> q_edge{0.05, 0.35, 0.15, 0.10, 0.50, 3.05};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q_edge, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, fk_e));
    const double tr_e = fk_e[0] + fk_e[5] + fk_e[10], s_e = std::sqrt(std::max(1e-12, tr_e + 1.0)) * 2.0;
    const std::array<double, 4> q_ew{0.25 * s_e, (fk_e[9] - fk_e[6]) / s_e, (fk_e[2] - fk_e[8]) / s_e, (fk_e[4] - fk_e[1]) / s_e};
    const auto psi_ack = SendIpc(req, "PLAN_CONTINUOUS_WELD_JOB", "pc-psi", ts, {{"job_id", "cont_psi"},
        {"seam_start_pose", MakePoseJson({fk_e[3], fk_e[7], fk_e[11]}, q_ew)},
        {"segments", nlohmann::json::array({{{"kind", "MOVE_L"}, {"target_pose", MakePoseJson({fk_e[3], fk_e[7] + 64.0, fk_e[11]}, q_ew)}, {"v_max_mm_s", 38.0}}})}});
    ASSERT_EQ(psi_ack.value("type", ""), "CONTINUOUS_WELD_JOB_PLANNED");
    EXPECT_TRUE(psi_ack["payload"].value("config_switch_recommended", false));
    EXPECT_GT(std::abs(psi_ack["payload"].value("best_psi_rad", 0.0)), 0.1);

    robotcore::kinematics::FkTransform fk_h{};
    ASSERT_TRUE(robotcore::kinematics::PoseToFkTransform(hm[0], hm[1], hm[2], hq[0], hq[1], hq[2], hq[3], fk_h));
    const std::array<double, 3> z_tcp{fk_h[2], fk_h[6], fk_h[10]}, ret_dir{-30.0 * z_tcp[0], -30.0 * z_tcp[1], -30.0 * z_tcp[2]};
    const std::array<double, 3> p0{hm[0], hm[1] + 35.0, hm[2] - 15.0}, p1{hm[0], hm[1] + 59.0, hm[2] - 15.0},
                                p2{hm[0] + 18.0, hm[1] + 59.0, hm[2] - 15.0}, pv{hm[0] + 26.0, hm[1] + 51.0, hm[2] - 15.0}, p3{hm[0] + 18.0, hm[1] + 43.0, hm[2] - 15.0};
    const nlohmann::json segs = nlohmann::json::array({
        {{"kind", "MOVE_L"}, {"target_pose", MakePoseJson(p1, hq)}, {"v_max_mm_s", 38.0}, {"a_max_mm_s2", 180.0}, {"j_max_mm_s3", 1200.0}, {"blend_radius_mm", 5.0}},
        {{"kind", "MOVE_L"}, {"target_pose", MakePoseJson(p2, hq)}, {"v_max_mm_s", 38.0}, {"a_max_mm_s2", 180.0}, {"j_max_mm_s3", 1200.0}, {"blend_radius_mm", 0.0}},
        {{"kind", "MOVE_C"}, {"via_pose", MakePoseJson(pv, hq)}, {"target_pose", MakePoseJson(p3, hq)}, {"v_max_mm_s", 32.0}, {"a_max_mm_s2", 160.0}, {"j_max_mm_s3", 1100.0}}});
    const nlohmann::json blk_world{{"schema_version", "world-snapshot/0.1"}, {"ts_ns", DefaultMonotonicNowNs()}, {"scene_revision", 1}, {"producer", "test"},
        {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", nlohmann::json::array()},
        {"obstacles", nlohmann::json::array({{{"obstacle_id", "clamp_blk"}, {"frame_id", "base"}, {"kind", "fixture"}, {"center_mm", p1}, {"half_extents_mm", {30.0, 30.0, 30.0}}, {"quat_wxyz", {1, 0, 0, 0}}}})}};
    EXPECT_EQ(SendIpc(req, "PLAN_CONTINUOUS_WELD_JOB", "pc-blk", ts, {{"job_id", "cont_blk"}, {"seam_start_pose", MakePoseJson(p0, hq)}, {"segments", segs}, {"world_snapshot", blk_world}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");

    const nlohmann::json wp_world{{"schema_version", "world-snapshot/0.1"}, {"ts_ns", DefaultMonotonicNowNs()}, {"scene_revision", 2}, {"producer", "test"},
        {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", nlohmann::json::array()},
        {"obstacles", nlohmann::json::array({
            {{"obstacle_id", "plate_wp"}, {"frame_id", "base"}, {"kind", "workpiece"}, {"center_mm", {p1[0] + 14.0 * z_tcp[0], p1[1] + 14.0 * z_tcp[1], p1[2] + 14.0 * z_tcp[2]}}, {"half_extents_mm", {6.0, 6.0, 6.0}}, {"quat_wxyz", {1, 0, 0, 0}}},
            {{"obstacle_id", "clamp_lat"}, {"frame_id", "base"}, {"kind", "fixture"}, {"center_mm", {hm[0] + 9.0, hm[1] + 86.5, hm[2] - 15.0}}, {"half_extents_mm", {8.0, 1.0, 8.0}}, {"quat_wxyz", {1, 0, 0, 0}}}})}};
    const auto pl_ack = SendIpc(req, "PLAN_CONTINUOUS_WELD_JOB", "pc-ok", ts, {{"job_id", "cont_b13_01"}, {"seam_start_pose", MakePoseJson(p0, hq)},
        {"segments", segs}, {"approach_offset_mm", ret_dir}, {"retract_offset_mm", ret_dir}, {"world_snapshot", wp_world}});
    ASSERT_EQ(pl_ack.value("type", ""), "CONTINUOUS_WELD_JOB_PLANNED") << pl_ack.dump();
    EXPECT_EQ(pl_ack["payload"].value("total_segments", 0u), 4u);
    EXPECT_EQ(pl_ack["payload"].value("weld_segments", 0u), 1u);
    const auto wv_obb = SendIpc(req, "WEAVE_CONFIG", "wv-obb-blk", ts, {{"pattern", "FIGURE8"}, {"amplitude_mm", 2.5}, {"wavelength_mm", 12.0}, {"figure8_ratio", 0.5}, {"lateral_dir_base", {0.7071, 0.7071, 0.0}}});
    EXPECT_EQ(wv_obb["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_NE(wv_obb["payload"].value("detail", "").find("OBB_COLLISION:clamp_lat"), std::string::npos);
    EXPECT_EQ(SendIpc(req, "GET_WELD_STATE", "gws-rb", ts)["payload"].value("weave_pattern", ""), "NONE");
    ASSERT_EQ(SendIpc(req, "WEAVE_CONFIG", "wv-cont-f8", ts, {{"pattern", "FIGURE8"}, {"amplitude_mm", 0.3}, {"wavelength_mm", 12.0}, {"figure8_ratio", 0.5}, {"lateral_dir_base", {0.7071, 0.7071, 0.0}}}).value("type", ""), "WEAVE_ACK");
    ASSERT_EQ(SendIpc(req, "WEAVE_CONFIG", "wv-cont-none", ts, {{"pattern", "NONE"}}).value("type", ""), "WEAVE_ACK");

    ASSERT_EQ(SendIpc(req, "START_JOB", "t1-dry", ts, {{"allow_t1_dry_run", true}}).value("type", ""), "JOB_STARTED");
    for (int i = 0; i < 600; ++i) {
        const auto ws = SendIpc(req, "GET_WELD_STATE", "ws1", ts)["payload"]; EXPECT_FALSE(ws.value("arc_on", true));
        if (SendIpc(req, "GET_STATUS", "st1", ts)["payload"].value("job_state", "") == "COMPLETED") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    ASSERT_EQ(SendIpc(req, "GET_STATUS", "st1d", ts)["payload"].value("job_state", ""), "COMPLETED");

    // Return home & run live AUTO arc over continuous blended seam
    ASSERT_EQ(SendIpc(req, "START_HOMING", "hm2", ts).value("type", ""), "HOMING_STATE");
    for (int i = 0; i < 300 && !SendIpc(req, "GET_STATUS", "st2", ts)["payload"].value("is_homed", false); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(15));
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "au", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "PLAN_CONTINUOUS_WELD_JOB", "pc-au", ts, {{"job_id", "cont_b13_au"}, {"seam_start_pose", MakePoseJson(p0, hq)}, {"segments", segs}}).value("type", ""), "CONTINUOUS_WELD_JOB_PLANNED");
    ASSERT_EQ(SendIpc(req, "START_JOB", "au-run", ts, {{"allow_t1_dry_run", false}}).value("type", ""), "JOB_STARTED");
    bool saw_arc = false;
    for (int i = 0; i < 700; ++i) {
        const auto ws = SendIpc(req, "GET_WELD_STATE", "wsa", ts)["payload"], st = SendIpc(req, "GET_STATUS", "sta", ts)["payload"];
        if (st.value("current_segment", 0u) <= 1u) EXPECT_FALSE(ws.value("arc_on", true));
        if (ws.value("arc_on", false)) saw_arc = true;
        if (st.value("job_state", "") == "COMPLETED" && ws.value("weld_state", "") == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(saw_arc);
    ASSERT_EQ(SendIpc(req, "GET_STATUS", "stad", ts)["payload"].value("job_state", ""), "COMPLETED");

    // 3. Laser 2D Scan-to-Weld preset/joint_type mapping + 6-weave post-accept recheck + D10 safety event
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "t1b", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "START_HOMING", "hm3", ts).value("type", ""), "HOMING_STATE");
    for (int i = 0; i < 300 && !SendIpc(req, "GET_STATUS", "st3", ts)["payload"].value("is_homed", false); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(15));
    ASSERT_EQ(SendIpc(req, "START_BASE_CALIBRATION", "bc0", ts, {{"frame_id", "wp_laser"}}).value("type", ""), "BASE_CALIBRATION_STARTED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "bp1", ts, {{"point_base_mm", {hm[0], hm[1], hm[2] - 25.0}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "bp2", ts, {{"point_base_mm", {hm[0] + 40.0, hm[1], hm[2] - 25.0}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "bp3", ts, {{"point_base_mm", {hm[0], hm[1] + 40.0, hm[2] - 25.0}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "FINISH_BASE_CALIBRATION", "bcf", ts).value("type", ""), "BASE_CALIBRATION_FINISHED");

    EXPECT_EQ(SendIpc(req, "SCAN_START", "sc-conf", ts, {{"workpiece_frame_id", "wp_laser"}, {"fixture_preset", "laser_v_groove"}, {"joint_type", "LAP_JOINT"}})["payload"].value("error_code", ""), "INVALID_PAYLOAD");
    ASSERT_EQ(SendIpc(req, "SCAN_START", "sc-lap", ts, {{"workpiece_frame_id", "wp_laser"}, {"joint_type", "LAP_JOINT"}, {"seam_length_mm", 16.0}}).value("type", ""), "SCAN_PROPOSAL_READY");
    EXPECT_EQ(seen_preset, "laser_lap");
    const auto sc_rep = SendIpc(req, "SCAN_START", "sc-lsr", ts, {{"workpiece_frame_id", "wp_laser"}, {"fixture_preset", "laser_v_groove"}, {"joint_type", "V_GROOVE"}, {"seam_length_mm", 16.0}});
    ASSERT_EQ(sc_rep.value("type", ""), "SCAN_PROPOSAL_READY");
    EXPECT_EQ(seen_preset, "laser_v_groove");
    EXPECT_EQ(seen_jtype, "V_GROOVE");
    ASSERT_EQ(SendIpc(req, "REVIEW_SEAM_PROPOSAL", "rv-acc", ts, {{"proposal_id", sc_rep["payload"]["proposal_id"]}, {"decision", "accept"}}).value("type", ""), "SEAM_PROPOSAL_REVIEWED");
    ASSERT_EQ(SendIpc(req, "WEAVE_CONFIG", "wv-f8-post", ts, {{"pattern", "FIGURE8"}, {"amplitude_mm", 0.8}, {"wavelength_mm", 12.0}, {"figure8_ratio", 0.55}, {"lateral_dir_base", {0.0, 1.0, 0.0}}}).value("type", ""), "WEAVE_ACK");

#ifdef _WIN32
    { std::ofstream(pins_dir / "estop_assert", std::ios::binary) << "1"; }
    for (int i = 0; i < 100 && SendIpc(req, "GET_STATUS", "es1", ts)["payload"].value("runner_state", "") != "FAULT_LATCHED"; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    { std::ofstream(pins_dir / "estop_release", std::ios::binary) << "1"; }
    for (int i = 0; i < 100 && SendIpc(req, "ACKNOWLEDGE_SAFETY_FAULT", "es2", ts, {{"operator_confirmed", true}}).value("type", "") != "FAULT_ACKNOWLEDGED"; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
#endif
    const auto dp_ack = SendIpc(req, "GET_DATAPLANE_STATE", "dp-st", ts);
    ASSERT_EQ(dp_ack.value("type", ""), "DATAPLANE_STATE");
    EXPECT_GT(dp_ack["payload"].value("d1_records_written", 0ULL), 0ULL);

    req.close();
#ifdef _WIN32
    { std::ofstream(stop_file, std::ios::binary) << "stop"; }
    ASSERT_EQ(WaitForSingleObject(proc.pi.hProcess, 8000), WAIT_OBJECT_0);
    DWORD exit_code = 99; ASSERT_TRUE(GetExitCodeProcess(proc.pi.hProcess, &exit_code)); EXPECT_EQ(exit_code, 0u);
#else
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
#endif
    const auto sess_dir = data_dir / "sessions" / "sess_b13u6";
    ASSERT_TRUE(std::filesystem::exists(sess_dir / "joint_states.jsonl"));
    ASSERT_TRUE(std::filesystem::exists(sess_dir / "dataplane_health.json"));
    ASSERT_TRUE(std::filesystem::exists(sess_dir / "weld_session_report.json"));
    ASSERT_TRUE(std::filesystem::exists(sess_dir / "summary.json"));
    std::vector<JointStateRecord> d1_recs;
    ASSERT_EQ(JointStateLogger::ReadSessionRecordsJsonl(sess_dir, d1_recs), LogStatus::OK);
    std::vector<uint64_t> d1_ts;
    d1_ts.reserve(d1_recs.size());
    for (const auto& r : d1_recs) d1_ts.push_back(r.ts_ns);
    ASSERT_FALSE(d1_ts.empty());
    auto check_stream_sync = [&](const std::filesystem::path& p) {
        std::ifstream in(p, std::ios::binary); ASSERT_TRUE(in.is_open()) << p;
        std::string line; std::size_t n = 0;
        while (std::getline(in, line)) {
            if (line.empty()) continue;
            const uint64_t t = nlohmann::json::parse(line, nullptr, false).value("ts_ns", 0ULL);
            const auto it = std::lower_bound(d1_ts.begin(), d1_ts.end(), t);
            uint64_t skew = UINT64_MAX;
            if (it != d1_ts.end()) skew = std::min(skew, *it - t);
            if (it != d1_ts.begin()) skew = std::min(skew, t - *(it - 1));
            EXPECT_LT(skew, 1000000ULL) << p.filename().string();
            ++n;
        }
        EXPECT_GT(n, 0u) << p.filename().string();
    };
    check_stream_sync(sess_dir / "weld_process.jsonl");
    check_stream_sync(sess_dir / "operator_events.jsonl");
    check_stream_sync(sess_dir / "ui_events.jsonl");
#ifdef _WIN32
    check_stream_sync(sess_dir / "safety_events.jsonl");
#endif
    std::vector<WeldProcessRecord> d3_recs;
    ASSERT_EQ(WeldProcessLogger::ReadRecordsJsonl(sess_dir / "weld_process.jsonl", d3_recs), LogStatus::OK);
    bool pre = false, arc = false, cra = false, post = false; uint64_t prev_ts = 0;
    for (const auto& r : d3_recs) {
        EXPECT_GE(r.ts_ns, prev_ts); prev_ts = r.ts_ns;
        EXPECT_FALSE(r.state == WeldState::IDLE && r.arc_on);
        if (r.state == WeldState::ARC_ACTIVE && r.arc_on && !r.dry_run) EXPECT_GT(r.requested_current_a, 0.0);
        pre |= (r.state == WeldState::PREFLOW); arc |= (r.state == WeldState::ARC_ACTIVE);
        cra |= (r.state == WeldState::CRATER_FILL); post |= (r.state == WeldState::POSTFLOW);
    }
    EXPECT_TRUE(pre && arc && cra && post);
}

TEST(ContinuousWeldDaemonIpcR3, Property_StepTrajectoryCollisionCatchesObbAndClearsFreeSpace) {
    robotcore::config::RobotPackage pkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/robot_package_e2_valid.yaml", pkg).ok);
    const ToolFrameSnapshot tool{"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    std::mt19937_64 rng(0xB1306A1ULL);
    std::uniform_real_distribution<double> dq(-0.12, 0.12);
    for (int i = 0; i < 20; ++i) {
        std::array<double, 6> q0{dq(rng), 0.35 + 0.2 * dq(rng), 0.15 + 0.2 * dq(rng), dq(rng), 0.45 + 0.2 * dq(rng), dq(rng)}, q1 = q0;
        q1[0] += 0.30;
        DiscreteStepTrajectory tr{{}, {}, q0, pkg.safety.cycle_ns, true, true};
        for (int s = 1; s <= 40; ++s) {
            auto qs = q0; qs[0] += 0.30 * (static_cast<double>(s) / 40.0);
            tr.q_steps.push_back(qs); tr.qd_steps.push_back({});
        }
        ValidatedSceneView clr{1000ULL, 1ULL, {}, true};
        CollisionCheckConfig cfg{};
        EXPECT_EQ(CheckStepTrajectoryCollisionFree(pkg, tool, {tr}, {false}, clr, 1500ULL, cfg).verdict, CollisionVerdict::CLEAR);
        EXPECT_EQ(CheckStepTrajectoryCollisionFree(pkg, tool, {tr}, {false}, clr, 500ULL, cfg).verdict, CollisionVerdict::SCENE_STALE);
        EXPECT_EQ(CheckStepTrajectoryCollisionFree(pkg, tool, {tr}, {false}, clr, 1000ULL + cfg.max_scene_age_ns + 1ULL, cfg).verdict, CollisionVerdict::SCENE_STALE);
        robotcore::kinematics::FkTransform fk_mid{};
        ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, tr.q_steps[19], tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk_mid));
        ValidatedSceneView blk = clr;
        blk.obstacles_base.push_back({"mid_obs", "fixture", {fk_mid[3], fk_mid[7], fk_mid[11]}, {6.0, 6.0, 6.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}});
        EXPECT_EQ(CheckPoseCollisionFree(pkg, tool, tr.start_q, blk, 1500ULL, cfg, false).verdict, CollisionVerdict::CLEAR);
        EXPECT_EQ(CheckPoseCollisionFree(pkg, tool, tr.q_steps.back(), blk, 1500ULL, cfg, false).verdict, CollisionVerdict::CLEAR);
        EXPECT_EQ(CheckStepTrajectoryCollisionFree(pkg, tool, {tr}, {false}, blk, 1500ULL, cfg).verdict, CollisionVerdict::OBB_COLLISION);
    }
}

TEST(ContinuousWeldDaemonIpcR3, Fuzz_10000AdversarialContinuousIpcAndStepCollisionFailClosed) {
    robotcore::config::RobotPackage pkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/robot_package_e2_valid.yaml", pkg).ok);
    const ToolFrameSnapshot tool{"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    SimulatedFeedbackPort fb{}; SimulatedWeldProcessPort wp{}; MotionSimRunner runner(fb); JobManager jobs(runner);
    const auto base = MakeScratch("fuzz"); std::filesystem::create_directories(base);
    WeldWorkflowCoordinator wcoord(runner, jobs, wp, {ROBOTCONTROLLER_FIXTURE_DIR, base, base}, nullptr);
    ScanToWeldCoordinator scoord(runner, jobs, &wcoord, {ROBOTCONTROLLER_FIXTURE_DIR, base, base}, "", nullptr);
    IpcDispatcher disp(runner, jobs, {ROBOTCONTROLLER_FIXTURE_DIR, base, base}, nullptr);
    disp.SetWeldCoordinator(&wcoord); disp.SetScanCoordinator(&scoord);
    (void)disp.HandleRawRequest(nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", "SELECT_ROBOT_MODEL"}, {"correlation_id", "f0"}, {"ts_ms", 1}, {"payload", {{"model_id", "robot_package_e2_valid"}}}}.dump());
    (void)disp.HandleRawRequest(nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", "SET_WELD_RECIPE"}, {"correlation_id", "f1"}, {"ts_ms", 2}, {"payload", {{"recipe_id", "r1"}, {"wire_feed_mm_min", 5000.0}, {"voltage_v", 20.0}, {"current_a", 160.0}, {"travel_speed_mm_s", 40.0}}}}.dump());

    std::mt19937_64 rng(0xB1306F2ULL);
    const double weird[6] = {-12.0, 12.0, 1e9, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), -1e308};
    ValidatedSceneView scene{1000ULL, 1ULL, {}, true}; CollisionCheckConfig cfg{};
    for (int i = 0; i < 10000; ++i) {
        const double v = weird[rng() % 6ULL];
        DiscreteStepTrajectory bad{{}, {}, {0, 0.35, 0.15, 0, 0.45, 0}, (i % 5 == 0) ? 0ULL : pkg.safety.cycle_ns, true, (i % 4 != 0)};
        if (i % 4 == 1) { bad.q_steps.push_back({v, 0.35, 0.15, 0, 0.45, 0}); bad.qd_steps.push_back({}); }
        else if (i % 4 == 2) { bad.q_steps.push_back({0, 0.35, 0.15, 0, 0.45, 0}); bad.qd_steps.push_back({std::numeric_limits<double>::quiet_NaN(), 0, 0, 0, 0, 0}); }
        else if (i % 4 == 3) { bad.q_steps.push_back({0, 0.35, 0.15, 0, 0.45, 0}); }
        EXPECT_NE(CheckStepTrajectoryCollisionFree(pkg, tool, {bad}, {false}, scene, 1500ULL, cfg).verdict, CollisionVerdict::CLEAR);
        if (i < 600) {
            const char* tp = (i % 3 == 0) ? "WEAVE_CONFIG" : ((i % 3 == 1) ? "PLAN_CONTINUOUS_WELD_JOB" : "SCAN_START");
            const nlohmann::json pl = (i % 3 == 0)
                ? nlohmann::json{{"pattern", "FIGURE8"}, {"amplitude_mm", i * 0.1}, {"wavelength_mm", (i & 1) ? -1.0 : 12.0}, {"figure8_ratio", (i & 2) ? 0.0 : 2.0}}
                : ((i % 3 == 1) ? nlohmann::json{{"job_id", (i & 1) ? "../bad" : "cj"}, {"seam_start_pose", {{"pos_mm", {1e9, 0, 0}}, {"quat_wxyz", {0, 0, 0, 0}}}}, {"segments", nlohmann::json::array()}}
                                : nlohmann::json{{"workpiece_frame_id", "wp"}, {"fixture_preset", "laser_v_groove"}, {"joint_type", "LAP_JOINT"}});
            const auto rep = nlohmann::json::parse(disp.HandleRawRequest(nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", tp}, {"correlation_id", "fz"}, {"ts_ms", 10 + i}, {"payload", pl}}.dump()), nullptr, false);
            EXPECT_EQ(rep.value("type", ""), "ERROR");
        }
    }
}

TEST(ContinuousWeldDaemonIpcR3, Timing_StepTrajectoryCollisionSub2Ms) {
    robotcore::config::RobotPackage pkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/robot_package_e2_valid.yaml", pkg).ok);
    const ToolFrameSnapshot tool{"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    std::array<double, 6> q0{0.0, 0.35, 0.15, 0.0, 0.45, 0.0};
    DiscreteStepTrajectory tr{}; tr.start_q = q0; tr.cycle_ns = pkg.safety.cycle_ns; tr.valid = true;
    tr.q_steps.assign(500, q0); tr.qd_steps.assign(500, {});
    ValidatedSceneView scene{1000ULL, 1ULL, {{"obs1", "fixture", {900.0, 400.0, 200.0}, {40.0, 40.0, 40.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}}}, true};
    CollisionCheckConfig cfg{};
    std::vector<double> us; us.reserve(200);
    for (int i = 0; i < 200; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(CheckStepTrajectoryCollisionFree(pkg, tool, {tr}, {false}, scene, 1500ULL, cfg).verdict, CollisionVerdict::CLEAR);
        const auto t1 = std::chrono::steady_clock::now();
        us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    std::sort(us.begin(), us.end());
    const double p99_us = us[(us.size() * 99u) / 100u];
    std::cout << "[B13-U6 TIMING] step_collision_p99_us=" << p99_us << std::endl;
    EXPECT_LT(p99_us, 2000.0);
}

}  // namespace
