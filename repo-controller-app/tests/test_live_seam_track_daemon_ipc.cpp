#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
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

nlohmann::json SendRaw(zmq::socket_t& req, const std::string& raw) {
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    return req.recv(rep, zmq::recv_flags::none) ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json::object();
}
nlohmann::json SendIpc(zmq::socket_t& req, const std::string& type, const std::string& cid, int64_t& ts, nlohmann::json payload = nlohmann::json::object()) {
    return SendRaw(req, nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type}, {"correlation_id", cid},
                                       {"ts_ms", ts++}, {"payload", payload.is_null() ? nlohmann::json::object() : std::move(payload)}}.dump());
}
DiskSpaceSample HealthyDisk(const std::filesystem::path&) noexcept { return {100ULL << 30, 60ULL << 30, true}; }

void WriteRobotFixtures(const std::filesystem::path& dir) {
    std::filesystem::create_directories(dir);
    std::filesystem::copy_file(std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml",
                               dir / "ma2010_analytical.yaml", std::filesystem::copy_options::overwrite_existing);
    std::ofstream(dir / "ur10e_cobot_weld.yaml", std::ios::binary | std::ios::trunc)
        << "name: ur10e_cobot_weld\nkinematics:\n  convention: standard_dh\n  ik_solver: auto\n  wrist_type: offset\n"
           "  home_position_deg: [0.0, -75.0, 95.0, -110.0, -90.0, 0.0]\n  tcp_xyz_mm: [0.0, 0.0, 120.0]\n  tcp_rpy_deg: [0.0, 0.0, 0.0]\n  joints:\n"
           "    - {name: j1, revolute: true, dh: {a_mm: 0.0, alpha_deg: 90.0, d_mm: 180.7, theta_offset_deg: 0.0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 150, max_acceleration_deg_s2: 500, max_jerk_deg_s3: 3000}}\n"
           "    - {name: j2, revolute: true, dh: {a_mm: -612.7, alpha_deg: 0.0, d_mm: 0.0, theta_offset_deg: 0.0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 150, max_acceleration_deg_s2: 500, max_jerk_deg_s3: 3000}}\n"
           "    - {name: j3, revolute: true, dh: {a_mm: -571.55, alpha_deg: 0.0, d_mm: 0.0, theta_offset_deg: 0.0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3600}}\n"
           "    - {name: j4, revolute: true, dh: {a_mm: 0.0, alpha_deg: 90.0, d_mm: 174.15, theta_offset_deg: 0.0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 210, max_acceleration_deg_s2: 650, max_jerk_deg_s3: 4000}}\n"
           "    - {name: j5, revolute: true, dh: {a_mm: 0.0, alpha_deg: -90.0, d_mm: 119.85, theta_offset_deg: 0.0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 210, max_acceleration_deg_s2: 650, max_jerk_deg_s3: 4000}}\n"
           "    - {name: j6, revolute: true, dh: {a_mm: 0.0, alpha_deg: 0.0, d_mm: 116.55, theta_offset_deg: 0.0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 240, max_acceleration_deg_s2: 750, max_jerk_deg_s3: 4500}}\n"
           "safety:\n  cycle_ns: 1000000\n  stale_feedback_ns: 5000000\n  stale_command_ns: 2000000\n  strictness: hard_reject\n  allow_seam_offset: true\n"
           "  check_velocity: true\n  check_acceleration: true\n  check_cartesian: true\n  check_singularity: true\n  check_process: true\n"
           "  workspace_x_min: -1800\n  workspace_x_max: 1800\n  workspace_y_min: -1800\n  workspace_y_max: 1800\n  workspace_z_min: -600\n  workspace_z_max: 1800\n"
           "  sigma_min_threshold: 0.005\n  jacobian_linear_scale_mm: 1000\n  torch_angle_max_deg: 120\n  travel_speed_max_mm_s: 400\n  wire_feed_max_mm_min: 12000\n  work_normal: [0, 0, -1]\n";
}

uint64_t NearestSkewNs(const std::vector<JointStateRecord>& d1, uint64_t ts) {
    auto it = std::lower_bound(d1.begin(), d1.end(), ts, [](const JointStateRecord& r, uint64_t t) { return r.ts_ns < t; });
    uint64_t best = UINT64_MAX;
    if (it != d1.end()) best = std::min(best, it->ts_ns - ts);
    if (it != d1.begin()) best = std::min(best, ts - std::prev(it)->ts_ns);
    return best;
}

std::string EnvStr(const char* name) {
#ifdef _WIN32
    char* val = nullptr; std::size_t len = 0;
    if (_dupenv_s(&val, &len, name) == 0 && val != nullptr) { std::string s(val); std::free(val); return s; }
    return {};
#else
    const char* v = std::getenv(name); return v != nullptr ? std::string(v) : std::string{};
#endif
}
}  // namespace

TEST(LiveSeamTrackDaemonIpcR3Test, UnitContractsSolverDispatchAndModePackageGates) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                      ("b15u5_unit_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto pkg_dir = base / "pkgs", jobs_dir = base / "jobs", data_dir = base / "data";
    WriteRobotFixtures(pkg_dir); std::filesystem::create_directories(jobs_dir);

    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0"; cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = pkg_dir; cfg.jobs_dir = jobs_dir; cfg.data_root = data_dir;
    cfg.session_id = "b15u5_unit"; cfg.cycle_sleep_us = 500; cfg.disk_probe_fn = &HealthyDisk;
    ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);

    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000);
    req.connect(host.BoundRepEndpoint());
    int64_t ts = 1;

    const auto st0 = SendIpc(req, "GET_SEAM_TRACKING_STATE", "u0", ts);
    ASSERT_EQ(st0.value("type", ""), "SEAM_TRACKING_STATE");
    EXPECT_FALSE(st0["payload"].value("configured", true));
    EXPECT_EQ(st0["payload"].value("active_ik_solver", ""), "UNCONFIGURED");
    EXPECT_EQ(SendIpc(req, "CONFIGURE_SEAM_TRACKING", "u0c", ts, {{"enabled", true}})["payload"].value("error_code", ""), "NOT_READY");

    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "m1", ts, {{"model_id", "ma2010_analytical"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    const auto st_ma = SendIpc(req, "GET_SEAM_TRACKING_STATE", "sma", ts)["payload"];
    EXPECT_EQ(st_ma.value("active_ik_solver", ""), "ANALYTICAL");
    EXPECT_EQ(st_ma.value("active_wrist_type", ""), "spherical");
    EXPECT_FALSE(st_ma.value("allow_seam_offset", true));
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "mauto", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    EXPECT_EQ(SendIpc(req, "CONFIGURE_SEAM_TRACKING", "cm1", ts, {{"enabled", true}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");

    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "m2", ts, {{"model_id", "ur10e_cobot_weld"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    const auto st_ur = SendIpc(req, "GET_SEAM_TRACKING_STATE", "sur", ts)["payload"];
    EXPECT_EQ(st_ur.value("active_ik_solver", ""), "NUMERICAL");
    EXPECT_EQ(st_ur.value("active_wrist_type", ""), "offset");
    EXPECT_TRUE(st_ur.value("allow_seam_offset", false));
    //SELECT_ROBOT_MODEL resets operation mode to MANUAL_T1 -> enabling live seam tracking in T1 must be MODE_FORBIDDEN
    EXPECT_EQ(SendIpc(req, "CONFIGURE_SEAM_TRACKING", "ct1", ts, {{"enabled", true}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    ASSERT_EQ(SendIpc(req, "CONFIGURE_SEAM_TRACKING", "coff", ts, {{"enabled", false}}).value("type", ""), "SEAM_TRACKING_CONFIG_ACK");

    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "uauto", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    EXPECT_EQ(SendIpc(req, "CONFIGURE_SEAM_TRACKING", "cbad1", ts, {{"enabled", true}, {"max_lateral_mm", 6.5}})["payload"].value("error_code", ""), "INVALID_PAYLOAD");
    EXPECT_EQ(SendIpc(req, "CONFIGURE_SEAM_TRACKING", "cbad2", ts, {{"enabled", true}, {"joint_preset", "bogus"}})["payload"].value("error_code", ""), "INVALID_PAYLOAD");
    ASSERT_EQ(SendIpc(req, "CONFIGURE_SEAM_TRACKING", "cok", ts, {{"enabled", true}, {"joint_preset", "lap"}, {"max_lateral_mm", 4.0}, {"max_height_mm", 3.5}}).value("type", ""), "SEAM_TRACKING_CONFIG_ACK");
    EXPECT_EQ(SendIpc(req, "GET_SEAM_TRACKING_STATE", "sarm", ts)["payload"].value("tracking_state", ""), "ARMED");

    // Switching back to MANUAL_T1 automatically disarms seam tracking
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "ut1", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    EXPECT_EQ(SendIpc(req, "GET_SEAM_TRACKING_STATE", "soff", ts)["payload"].value("tracking_state", ""), "OFF");
    ASSERT_EQ(SendIpc(req, "RESET_SEAM_TRACKING", "rst", ts).value("type", ""), "SEAM_TRACKING_RESET_ACK");
    EXPECT_EQ(host.Stop(), DaemonStatus::OK);
}

TEST(LiveSeamTrackDaemonIpcR3Test, PropertyLiveCobotThermalDriftPerceptionCrashIsolationFuzzAndTiming) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                      ("b15u5_prop_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto pkg_dir = base / "pkgs", jobs_dir = base / "jobs", data_dir = base / "data", pin_dir = base / "pins";
    WriteRobotFixtures(pkg_dir); std::filesystem::create_directories(jobs_dir); std::filesystem::create_directories(pin_dir);

    const auto sess_dir = data_dir / "sessions" / "b15u5_live";
    std::string perc_ep;
    const std::string perc_exe = EnvStr("ROBOTCONTROLLER_PERCEPTION_DAEMON_EXE");
    const bool use_real_perc = !perc_exe.empty() && std::filesystem::exists(perc_exe);
#ifdef _WIN32
    PROCESS_INFORMATION pi{}; bool real_started = false;
    if (use_real_perc) {
        const auto p_ready = base / "perc_ready.json", p_stop = base / "perc_stop.flag";
        std::wstring cmd = L"\"" + std::filesystem::path(perc_exe).wstring() + L"\" --rep tcp://127.0.0.1:0 --ready-file \"" +
                           p_ready.wstring() + L"\" --stop-file \"" + p_stop.wstring() + L"\" --data-dir \"" + sess_dir.wstring() + L"\"";
        STARTUPINFOW si{}; si.cb = sizeof(si); std::vector<wchar_t> buf(cmd.begin(), cmd.end()); buf.push_back(L'\0');
        ASSERT_TRUE(CreateProcessW(nullptr, buf.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi));
        real_started = true;
        for (int i = 0; i < 300; ++i) {
            if (std::filesystem::exists(p_ready)) { std::ifstream in(p_ready, std::ios::binary); auto rj = nlohmann::json::parse(in, nullptr, false); if (rj.is_object() && rj.contains("rep_endpoint")) { perc_ep = rj["rep_endpoint"].get<std::string>(); break; } }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        ASSERT_FALSE(perc_ep.empty());
    }
#endif
    zmq::context_t pctx(1); zmq::socket_t mock_rep(pctx, zmq::socket_type::rep);
    std::atomic<bool> stop_mock{false}, inject_future_ts{false}; uint64_t mock_seq = 0;
    std::thread mock_thr;
    if (perc_ep.empty()) {
        mock_rep.set(zmq::sockopt::linger, 0); mock_rep.bind("tcp://127.0.0.1:0");
        perc_ep = mock_rep.get(zmq::sockopt::last_endpoint);
        mock_thr = std::thread([&]() {
            while (!stop_mock.load(std::memory_order_acquire)) {
                zmq::pollitem_t it{mock_rep.handle(), 0, ZMQ_POLLIN, 0};
                zmq::poll(&it, 1, std::chrono::milliseconds(5));
                if ((it.revents & ZMQ_POLLIN) == 0) continue;
                zmq::message_t m; if (!mock_rep.recv(m, zmq::recv_flags::dontwait)) continue;
                const auto r = nlohmann::json::parse(m.to_string(), nullptr, false);
                const std::string cid = r.value("correlation_id", ""), t = r.value("type", "");
                if (t == "LASER_PROFILE_TRACK") {
                    const auto& pl = r["payload"];
                    const uint64_t pts = inject_future_ts.load(std::memory_order_acquire) ? (UINT64_MAX / 2ULL)
                        : pl.value("ts_ns", static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()));
                    const bool lost = pl.contains("points_xz_mm") && pl["points_xz_mm"].is_array() && pl["points_xz_mm"].empty();
                    const double rx = lost ? 0.0 : pl.value("root_x_mm", 0.0), rz = lost ? 0.0 : pl.value("root_z_mm", 0.0);
                    std::filesystem::create_directories(sess_dir);
                    const uint64_t d9_ts = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
                    { std::ofstream d9(sess_dir / "ai_predictions.jsonl", std::ios::binary | std::ios::app);
                      d9 << nlohmann::json{{"schema_version", "ai-prediction/0.1"}, {"ts_ns", d9_ts}, {"proposal_id", "ltrk_" + std::to_string(++mock_seq)},
                                           {"model", "laser_kalman_tracker_v1"}, {"model_version", "0.1.0"}, {"confidence", lost ? 0.0 : 0.96}}.dump() << "\n"; }
                    mock_rep.send(zmq::buffer(nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "LASER_TRACK_PROPOSAL"}, {"correlation_id", cid}, {"ts_ms", 10},
                        {"payload", {{"ok", true}, {"proposal", {{"ts_ns", pts}, {"valid", !lost}, {"tracking_lost", lost}, {"clamped", false}, {"review_status", "proposal"},
                         {"lateral_offset_mm", rx}, {"height_offset_mm", rz}, {"vel_x_mm_s", 0.0}, {"vel_z_mm_s", 0.0}, {"seam_point_base_mm", {0.0, rx, rz}}, {"confidence", lost ? 0.0 : 0.96}, {"lost_frames", lost ? 5u : 0u}}}}}}.dump()), zmq::send_flags::none);
                }
            }
        });
    }

    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0"; cfg.pub_endpoint = "tcp://127.0.0.1:0"; cfg.perception_rep_endpoint = perc_ep;
    cfg.packages_dir = pkg_dir; cfg.jobs_dir = jobs_dir; cfg.data_root = data_dir; cfg.sim_pin_dir = pin_dir;
    cfg.session_id = "b15u5_live"; cfg.cycle_sleep_us = 500; cfg.d1_decimation_stride = 1; cfg.disk_probe_fn = &HealthyDisk;
    ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);

    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 4000);
    req.connect(host.BoundRepEndpoint());
    int64_t ts = 1;

    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "c1", ts, {{"model_id", "ur10e_cobot_weld"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    ASSERT_TRUE(SendIpc(req, "START_HOMING", "c2", ts)["payload"].value("ok", false));
    for (int i = 0; i < 300 && !SendIpc(req, "GET_STATUS", "ch", ts)["payload"].value("is_homed", false); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    ASSERT_TRUE(SendIpc(req, "GET_STATUS", "ch2", ts)["payload"].value("is_homed", false));
    ASSERT_TRUE(SendIpc(req, "RECORD_WAYPOINT", "cw", ts, {{"kind", "CARTESIAN"}, {"speed_scale", 0.25}})["payload"].value("ok", false));
    ASSERT_TRUE(SendIpc(req, "SAVE_TEACH_PATH", "cs", ts, {{"job_id", "seed_ur"}, {"clear_after_save", true}})["payload"].value("ok", false));
    robotcontroller::jobs::WaypointJob seed{};
    ASSERT_EQ(robotcontroller::jobs::JobManager::ReadJobFromFile(jobs_dir / "seed_ur.json", seed), robotcontroller::jobs::JobStatus::OK);
    const auto hp = seed.waypoints.front().pos_mm; const auto hq = seed.waypoints.front().quat_wxyz;

    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "cr", ts, {{"recipe_id", "cobot_mig"}, {"wire_feed_mm_min", 5500.0}, {"voltage_v", 19.5}, {"current_a", 160.0},
        {"travel_speed_mm_s", 35.0}, {"preflow_ms", 2.0}, {"postflow_ms", 2.0}}).value("type", ""), "WELD_RECIPE_ACK");
    ASSERT_EQ(SendIpc(req, "WEAVE_CONFIG", "cwv", ts, {{"pattern", "SINUSOIDAL"}, {"amplitude_mm", 0.8}, {"wavelength_mm", 24.0}, {"lateral_dir_base", {0.0, 1.0, 0.0}}}).value("type", ""), "WEAVE_ACK");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "cauto", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");

    const nlohmann::json p0{{"pos_mm", {hp[0], hp[1], hp[2]}}, {"quat_wxyz", hq}}, p1{{"pos_mm", {hp[0] + 45.0, hp[1], hp[2]}}, {"quat_wxyz", hq}};
    const auto plan_rep = SendIpc(req, "PLAN_CONTINUOUS_WELD_JOB", "cp", ts, {{"job_id", "ur_seam_01"}, {"seam_start_pose", p0}, {"approach_offset_mm", {0.0, 0.0, 8.0}}, {"retract_offset_mm", {0.0, 0.0, 8.0}},
        {"segments", nlohmann::json::array({{{"kind", "MOVE_L"}, {"target_pose", p1}, {"v_max_mm_s", 35.0}}})}});
    ASSERT_EQ(plan_rep.value("type", ""), "CONTINUOUS_WELD_JOB_PLANNED") << plan_rep.dump();

    { std::ofstream(pin_dir / "seam_drift.txt", std::ios::binary | std::ios::trunc) << "2.2 -1.3\n"; }
    ASSERT_EQ(SendIpc(req, "CONFIGURE_SEAM_TRACKING", "ctrk", ts, {{"enabled", true}, {"joint_preset", "v_groove"}, {"max_lateral_mm", 4.0},
        {"max_height_mm", 3.5}, {"max_step_rate_mm_s", 25.0}, {"seam_tangent_base", {1.0, 0.0, 0.0}}, {"surface_normal_base", {0.0, 0.0, 1.0}}}).value("type", ""), "SEAM_TRACKING_CONFIG_ACK");

    ASSERT_EQ(SendIpc(req, "START_JOB", "cstart", ts, {{"allow_t1_dry_run", false}}).value("type", ""), "JOB_STARTED");
    bool saw_tracking = false; double peak_lat_y = 0.0, min_hgt_z = 0.0;
    for (int i = 0; i < 400; ++i) {
        const auto sp = SendIpc(req, "GET_SEAM_TRACKING_STATE", "sp" + std::to_string(i), ts)["payload"];
        if (sp.value("tracking_state", "") == "TRACKING") {
            const auto app = sp["applied_offset_base_mm"];
            peak_lat_y = std::max(peak_lat_y, app[1].get<double>());
            min_hgt_z = std::min(min_hgt_z, app[2].get<double>());
            if (peak_lat_y > 1.2 && min_hgt_z < -0.7) { saw_tracking = true; break; }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(8));
    }
    ASSERT_TRUE(saw_tracking) << "peak_lat_y=" << peak_lat_y << " min_hgt_z=" << min_hgt_z;

    // Untrusted future perception ts_ns (hermetic lane) + hot-kill perception mid-weld (F068): PERCEPTION_OFFLINE + decay to 0!
    if (!use_real_perc) {
        inject_future_ts.store(true, std::memory_order_release);
        bool rej_future = false;
        for (int i = 0; i < 40 && !rej_future; ++i) {
            rej_future = SendIpc(req, "GET_SEAM_TRACKING_STATE", "sf" + std::to_string(i), ts)["payload"].value("tracking_state", "") == "PERCEPTION_OFFLINE";
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        EXPECT_TRUE(rej_future);
    }
#ifdef _WIN32
    if (real_started) { TerminateProcess(pi.hProcess, 1); WaitForSingleObject(pi.hProcess, 2000); CloseHandle(pi.hThread); CloseHandle(pi.hProcess); real_started = false; }
#endif
    stop_mock.store(true, std::memory_order_release);
    if (mock_thr.joinable()) mock_thr.join();
    mock_rep.close();

    bool saw_offline = false;
    for (int i = 0; i < 500; ++i) {
        const auto sp = SendIpc(req, "GET_SEAM_TRACKING_STATE", "so" + std::to_string(i), ts)["payload"];
        if (sp.value("tracking_state", "") == "PERCEPTION_OFFLINE") saw_offline = true;
        const auto st = SendIpc(req, "GET_STATUS", "st" + std::to_string(i), ts)["payload"];
        if (st.value("job_state", "") == "COMPLETED" && st.value("runner_state", "") == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(saw_offline);
    const auto fin_st = SendIpc(req, "GET_STATUS", "sfin", ts)["payload"];
    EXPECT_EQ(fin_st.value("job_state", ""), "COMPLETED");
    EXPECT_EQ(fin_st.value("runner_state", ""), "IDLE");
    EXPECT_EQ(SendIpc(req, "GET_IO_STATE", "sio", ts)["payload"].value("safety_verdict", -1), 0);
    const auto fin_app = SendIpc(req, "GET_SEAM_TRACKING_STATE", "spfin", ts)["payload"]["applied_offset_base_mm"];
    EXPECT_NEAR(fin_app[0].get<double>(), 0.0, 1e-4);
    EXPECT_NEAR(fin_app[1].get<double>(), 0.0, 1e-4);
    EXPECT_NEAR(fin_app[2].get<double>(), 0.0, 1e-4);
    ASSERT_EQ(SendIpc(req, "RESET_SEAM_TRACKING", "srst", ts).value("type", ""), "SEAM_TRACKING_RESET_ACK");

    // Fuzz & Timing (300 malformed/boundary payloads + 150 GET_SEAM_TRACKING_STATE RTT samples)
    std::mt19937 rng(0xB1505F22u);
    for (int i = 0; i < 300; ++i) {
        const uint32_t v = rng(), k = v % 4u;
        const auto r = (k == 0u) ? SendRaw(req, "{corrupt_seam_" + std::to_string(v))
                     : (k == 1u) ? SendIpc(req, "CONFIGURE_SEAM_TRACKING", "fz" + std::to_string(i), ts, {{"enabled", true}, {"max_lateral_mm", -1.0 * static_cast<double>((v % 20u) + 1u)}})
                     : (k == 2u) ? SendIpc(req, "CONFIGURE_SEAM_TRACKING", "fz" + std::to_string(i), ts, {{"enabled", "not_bool"}, {"seam_tangent_base", {0.0, 0.0, 0.0}}})
                                 : SendIpc(req, "CONFIGURE_SEAM_TRACKING", "fz" + std::to_string(i), ts, {{"enabled", true}, {"max_step_rate_mm_s", 999.0}});
        ASSERT_TRUE(r.is_object());
        EXPECT_EQ(r.value("type", ""), "ERROR");
    }
    std::vector<double> rtts_us; rtts_us.reserve(150);
    for (int i = 0; i < 150; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(SendIpc(req, "GET_SEAM_TRACKING_STATE", "tm" + std::to_string(i), ts).value("type", ""), "SEAM_TRACKING_STATE");
        rtts_us.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
    }
    std::sort(rtts_us.begin(), rtts_us.end());
    const double p50_us = rtts_us[75], p99_us = rtts_us[148];
    std::cout << "[SEAM_IPC_RTT_US] p50_us=" << p50_us << " p99_us=" << p99_us << " real_perc=" << (use_real_perc ? 1 : 0) << "\n";
    EXPECT_LT(p99_us, 8000.0);

    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
    std::vector<JointStateRecord> d1;
    ASSERT_EQ(JointStateLogger::ReadRecordsJsonl(sess_dir / "joint_states.jsonl", d1), LogStatus::OK);
    ASSERT_FALSE(d1.empty());
    uint64_t d3_cnt = 0, d7_cfg = 0, d7_rst = 0, d9_cnt = 0, max_skew_ns = 0;
    for (const char* fn : {"weld_process.jsonl", "operator_events.jsonl", "ui_events.jsonl", "ai_predictions.jsonl", "safety_events.jsonl"}) {
        std::ifstream in(sess_dir / fn, std::ios::binary); if (!in.is_open()) continue;
        for (std::string ln; std::getline(in, ln);) {
            if (ln.empty()) continue;
            const auto j = nlohmann::json::parse(ln, nullptr, false); ASSERT_TRUE(j.is_object());
            max_skew_ns = std::max(max_skew_ns, NearestSkewNs(d1, j.value("ts_ns", 0ULL)));
            if (std::string(fn) == "weld_process.jsonl") ++d3_cnt;
            if (std::string(fn) == "operator_events.jsonl" && j.value("action", "") == "configure_seam_tracking") ++d7_cfg;
            if (std::string(fn) == "operator_events.jsonl" && j.value("action", "") == "reset_seam_tracking") ++d7_rst;
            if (std::string(fn) == "ai_predictions.jsonl") { EXPECT_EQ(j.value("model", ""), "laser_kalman_tracker_v1"); ++d9_cnt; }
        }
    }
    EXPECT_GT(d3_cnt, 0ULL); EXPECT_GT(d7_cfg, 0ULL); EXPECT_GT(d7_rst, 0ULL); EXPECT_GT(d9_cnt, 0ULL);
    EXPECT_LE(max_skew_ns, 1000000ULL) << "max_skew_ns=" << max_skew_ns;
}
