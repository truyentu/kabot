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
using namespace robotcontroller::dataplane; using namespace robotcontroller::ipc;
nlohmann::json SendRaw(zmq::socket_t& req, const std::string& raw) { req.send(zmq::buffer(raw), zmq::send_flags::none); zmq::message_t rep; return req.recv(rep, zmq::recv_flags::none) ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json::object(); }
nlohmann::json SendIpc(zmq::socket_t& req, const std::string& type, const std::string& cid, int64_t& ts, nlohmann::json payload = nlohmann::json::object()) { return SendRaw(req, nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type}, {"correlation_id", cid}, {"ts_ms", ts++}, {"payload", payload.is_null() ? nlohmann::json::object() : std::move(payload)}}.dump()); }
DiskSpaceSample HealthyDisk(const std::filesystem::path&) noexcept { return {100ULL << 30, 60ULL << 30, true}; }
std::array<double, 16> MakeSe3Rpy(double x, double y, double z, double r, double p, double yw) { const double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p), cy = std::cos(yw), sy = std::sin(yw); return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x, sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y, -sp, cp * sr, cp * cr, z, 0, 0, 0, 1}; }
std::array<double, 16> MulSe3(const std::array<double, 16>& a, const std::array<double, 16>& b) { std::array<double, 16> c{}; for (std::size_t r = 0; r < 4u; ++r) for (std::size_t k = 0; k < 4u; ++k) c[r * 4u + k] = a[r * 4u] * b[k] + a[r * 4u + 1u] * b[4u + k] + a[r * 4u + 2u] * b[8u + k] + a[r * 4u + 3u] * b[12u + k]; return c; }
void Make4PinSamples(const std::filesystem::path& yaml, const std::array<double, 3>& bxyz, const std::array<double, 3>& brpy, robotcore::kinematics::PositionerConfigPod& pcfg, nlohmann::json& tcp_s, nlohmann::json& ext_s, nlohmann::json* deg_s = nullptr) {
    robotcore::config::RobotPackage pkg8{}; ASSERT_TRUE(robotcore::config::LoadRobotPackage(yaml.u8string(), pkg8).ok); ASSERT_TRUE(robotcontroller::planning::BuildPositionerConfigFromPackage(pkg8, pcfg));
    pcfg.base_xyz_mm = bxyz; pcfg.base_rpy_rad = brpy; tcp_s = nlohmann::json::array(); ext_s = nlohmann::json::array(); if (deg_s) *deg_s = nlohmann::json::array();
    for (const auto& ep : std::array<std::array<double, 2>, 5>{{{0.0, 0.0}, {0.35, 0.70}, {-0.32, -0.80}, {0.28, 1.85}, {-0.25, -1.90}}}) {
        robotcore::kinematics::PositionerFkResultPod fk{}; ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(pcfg, ep[0], ep[1], fk, true), robotcore::kinematics::PositionerStatus::OK);
        const auto& m = fk.world_to_faceplate; tcp_s.push_back({m[0] * 110.0 - m[1] * 45.0 + m[2] * 35.0 + m[3], m[4] * 110.0 - m[5] * 45.0 + m[6] * 35.0 + m[7], m[8] * 110.0 - m[9] * 45.0 + m[10] * 35.0 + m[11]});
        if (deg_s) deg_s->push_back({m[2] * 35.0 + m[3], m[6] * 35.0 + m[7], m[10] * 35.0 + m[11]}); ext_s.push_back({ep[0], ep[1]});
    }
}
void WriteFixtures(const std::filesystem::path& dir) {
    std::filesystem::create_directories(dir);
    std::filesystem::copy_file(std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml", dir / "ma2010_analytical.yaml", std::filesystem::copy_options::overwrite_existing);
    std::ofstream(dir / "ma2010_d500_8axis.yaml", std::ios::binary | std::ios::trunc)
        << "name: ma2010_d500_8axis\nkinematics: {convention: standard_dh, ik_solver: auto, wrist_type: spherical, tcp_xyz_mm: [0, 0, 100], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: [{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}},{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\n"
        << "external_axes: {base_xyz_mm: [-980, 0, 840], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 120], faceplate_rpy_deg: [0, 0, 0], joints: [{name: E1, type: rotary, origin_xyz_mm: [0, 0, 260], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], home_deg: 0, limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}},{name: E2, type: rotary, origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], home_deg: 0, limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}]}\n"
        << "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -3000, workspace_x_max: 3000, workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
}
ControllerDaemonConfig MakeCfg(const std::filesystem::path& base, const std::string& sid, const std::string& perc_ep = "", uint32_t stride = 10u) {
    WriteFixtures(base / "pkgs"); std::filesystem::create_directories(base / "jobs");
    ControllerDaemonConfig c{}; c.rep_endpoint = "tcp://127.0.0.1:0"; c.pub_endpoint = "tcp://127.0.0.1:0"; c.perception_rep_endpoint = perc_ep;
    c.perception_timeout_ms = 420; c.packages_dir = base / "pkgs"; c.jobs_dir = base / "jobs"; c.data_root = base / "data";
    c.session_id = sid; c.cycle_sleep_us = 300; c.d1_decimation_stride = stride; c.disk_probe_fn = &HealthyDisk; return c;
}
void HomeModel(zmq::socket_t& req, const char* mid, int64_t& ts) {
    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "sel", ts, {{"model_id", mid}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK"); ASSERT_EQ(SendIpc(req, "START_HOMING", "hm", ts, {{"speed_scale", 0.25}}).value("type", ""), "HOMING_STATE");
    for (int i = 0; i < 1500; ++i) { const auto s = SendIpc(req, "GET_STATUS", "hs", ts)["payload"]; if (s.value("is_homed", false) && s.value("runner_state", "") == "IDLE") return; std::this_thread::sleep_for(std::chrono::milliseconds(8)); } FAIL() << "Homing timed out";
}
void WaitIdle(zmq::socket_t& req, int64_t& ts) { for (int i = 0; i < 1500; ++i) { if (SendIpc(req, "GET_STATUS", "wi", ts)["payload"].value("runner_state", "") == "IDLE") return; std::this_thread::sleep_for(std::chrono::milliseconds(8)); } FAIL() << "Motion idle timeout"; }
uint64_t NearestSkewNs(const std::vector<JointStateRecord>& d1, uint64_t ts) { auto it = std::lower_bound(d1.begin(), d1.end(), ts, [](const JointStateRecord& r, uint64_t t) { return r.ts_ns < t; }); uint64_t b = UINT64_MAX; if (it != d1.end()) b = std::min(b, it->ts_ns - ts); if (it != d1.begin()) b = std::min(b, ts - std::prev(it)->ts_ns); return b; }
std::string EnvStr(const char* n) {
#ifdef _WIN32
    char* v = nullptr; std::size_t l = 0; if (_dupenv_s(&v, &l, n) == 0 && v != nullptr) { std::string s(v); std::free(v); return s; } return {};
#else
    const char* v = std::getenv(n); return v ? std::string(v) : std::string{};
#endif
}
}  // namespace

TEST(MultiSeamCadZoneDaemonIpcR3Test, UnitExternalRoot4PinWorkspaceZonesAndCoordinatedQpJogGates) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b17u6_unit_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ControllerDaemonHost host(MakeCfg(base, "b17u6_unit")); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    robotcore::kinematics::PositionerConfigPod true_pos{}; nlohmann::json tcp_s, ext_s, deg_s;
    Make4PinSamples(base / "pkgs" / "ma2010_d500_8axis.yaml", {-972.5, 14.0, 845.0}, {0.02, -0.03, 0.05}, true_pos, tcp_s, ext_s, &deg_s);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 4000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1;
    EXPECT_EQ(SendIpc(req, "GET_MULTISEAM_CAD_ZONE_STATE", "s0", ts).value("type", ""), "MULTISEAM_CAD_ZONE_STATE");
    EXPECT_EQ(SendIpc(req, "GET_WORKSPACE_ZONES", "z0", ts).value("type", ""), "WORKSPACE_ZONES_STATE");
    HomeModel(req, "ma2010_d500_8axis", ts);
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "au", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    for (const char* cmd : {"CONFIGURE_WORKSPACE_ZONES", "CALIBRATE_EXTERNAL_ROOT_4PIN", "JOG_RTCP_COORDINATED"})
        EXPECT_EQ(SendIpc(req, cmd, "mf", ts, {})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "t1", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    EXPECT_EQ(SendIpc(req, "CONFIGURE_WORKSPACE_ZONES", "zemp", ts, {})["payload"].value("error_code", ""), "INVALID_PAYLOAD");
    EXPECT_EQ(SendIpc(req, "CALIBRATE_EXTERNAL_ROOT_4PIN", "deg", ts, {{"tcp_samples_base_mm", deg_s}, {"ext_samples_rad", ext_s}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    const auto c4 = SendIpc(req, "CALIBRATE_EXTERNAL_ROOT_4PIN", "c4", ts, {{"tcp_samples_base_mm", tcp_s}, {"ext_samples_rad", ext_s}});
    ASSERT_EQ(c4.value("type", ""), "EXTERNAL_ROOT_4PIN_CALIBRATED") << c4.dump();
    EXPECT_LT(c4["payload"].value("rms_error_mm", 99.0), 1.0e-3); EXPECT_NEAR(c4["payload"]["base_xyz_mm"][0].get<double>(), -972.5, 1.0e-2);

    const auto hp = SendIpc(req, "GET_JOINT_POSITIONS", "hp", ts)["payload"]["tcp_xyz_mm"].get<std::array<double, 3>>();
    const nlohmann::json cz1 = nlohmann::json::array({{{"id", 3}, {"mode", "INSIDE_STOP"}, {"check_flange_and_wrist", true}, {"origin_xyz_mm", {hp[0] + 4.0, hp[1], hp[2]}}, {"origin_rpy_rad", {0, 0, 0}}, {"min_xyz_mm", {-3.0, -40, -40}}, {"max_xyz_mm", {40, 40, 40}}}});
    const nlohmann::json az1 = nlohmann::json::array({{{"id", 4}, {"mode", "INSIDE_STOP"}, {"axis_mask", 1}, {"min_rad", {0.005, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}}, {"max_rad", {0.5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}}}, {{"id", 5}, {"mode", "INSIDE_STOP"}, {"axis_mask", 64}, {"min_rad", {0, 0, 0, 0, 0, 0, -0.5, 0, 0, 0, 0}}, {"max_rad", {0, 0, 0, 0, 0, 0, -0.005, 0, 0, 0, 0}}}});
    ASSERT_EQ(SendIpc(req, "CONFIGURE_WORKSPACE_ZONES", "cz1", ts, {{"cartesian_zones", cz1}, {"axis_zones", az1}}).value("type", ""), "WORKSPACE_ZONES_CONFIGURED");
    EXPECT_EQ(SendIpc(req, "JOG_JOINT", "jblk", ts, {{"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.20}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_EQ(SendIpc(req, "JOG_CARTESIAN", "cblk", ts, {{"dx_mm", 8.0}, {"dy_mm", 0.0}, {"dz_mm", 0.0}, {"speed_scale", 0.20}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_EQ(SendIpc(req, "JOG_RTCP_COORDINATED", "rblk", ts, {{"mode", "LOCKED_TCP_POSITIONER"}, {"delta_e1_rad", -0.04}, {"duration_s", 0.45}, {"speed_scale", 0.20}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_EQ(SendIpc(req, "PLAN_CONTINUOUS_WELD_JOB", "cwblk", ts, {{"job_id", "cw_z"}, {"seam_start_pose", {{"pos_mm", {hp[0] + 10.0, hp[1], hp[2]}}, {"quat_wxyz", {0, 1, 0, 0}}}}, {"segments", nlohmann::json::array({{{"kind", "MOVE_L"}, {"target_pose", {{"pos_mm", {hp[0] + 20.0, hp[1], hp[2]}}, {"quat_wxyz", {0, 1, 0, 0}}}}}})}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "re8", ts, {{"model_id", "ma2010_d500_8axis"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    EXPECT_EQ(SendIpc(req, "JOG_JOINT", "unh_j", ts, {{"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.20}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_EQ(SendIpc(req, "JOG_CARTESIAN", "unh_c", ts, {{"dx_mm", 8.0}, {"dy_mm", 0.0}, {"dz_mm", 0.0}, {"speed_scale", 0.20}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    HomeModel(req, "ma2010_d500_8axis", ts);
    ASSERT_EQ(SendIpc(req, "CONFIGURE_WORKSPACE_ZONES", "cz0", ts, {{"cartesian_zones", nlohmann::json::array()}, {"axis_zones", nlohmann::json::array()}}).value("type", ""), "WORKSPACE_ZONES_CONFIGURED");

    EXPECT_EQ(SendIpc(req, "JOG_RTCP_COORDINATED", "tfast", ts, {{"mode", "WORKPIECE_TWIST"}, {"twist_wp_mm_rad_s", {280, 0, 0, 0, 0, 0}}, {"duration_s", 0.35}, {"speed_scale", 0.20}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    const auto jl = SendIpc(req, "JOG_RTCP_COORDINATED", "jlk", ts, {{"mode", "LOCKED_TCP_POSITIONER"}, {"delta_e1_rad", 0.04}, {"delta_e2_rad", -0.05}, {"duration_s", 0.45}, {"speed_scale", 0.20}});
    ASSERT_EQ(jl.value("type", ""), "RTCP_COORDINATED_JOG_STARTED") << jl.dump();
    EXPECT_LT(jl["payload"].value("max_locked_tcp_pos_err_mm", 9.0), 0.05); EXPECT_LE(jl["payload"].value("max_base_tcp_speed_mm_s", 999.0), 250.0); WaitIdle(req, ts);
    ASSERT_EQ(SendIpc(req, "JOG_RTCP_COORDINATED", "jtw", ts, {{"mode", "WORKPIECE_TWIST"}, {"twist_wp_mm_rad_s", {30, 0, 0, 0, 0, 0}}, {"seam_normal_wp", {0, 0, 1}}, {"duration_s", 0.35}, {"speed_scale", 0.20}}).value("type", ""), "RTCP_COORDINATED_JOG_STARTED"); WaitIdle(req, ts);

    HomeModel(req, "ma2010_analytical", ts);
    const auto bad_zdir = base / "jobs" / "tools" / "zones" / "ma2010_analytical"; std::filesystem::create_directories(bad_zdir);
    { std::ofstream(bad_zdir / "workspace_zones_rev_000001.json", std::ios::binary) << "{corrupt"; }
    EXPECT_EQ(SendIpc(req, "CONFIGURE_WORKSPACE_ZONES", "zc", ts, {{"cartesian_zones", nlohmann::json::array()}})["payload"].value("error_code", ""), "IO_ERROR");
    EXPECT_EQ(SendIpc(req, "JOG_JOINT", "jzc", ts, {{"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.20}})["payload"].value("error_code", ""), "IO_ERROR");
    EXPECT_EQ(SendIpc(req, "START_HOMING", "hzc", ts, {{"speed_scale", 0.20}})["payload"].value("error_code", ""), "IO_ERROR");
    EXPECT_EQ(SendIpc(req, "LOAD_JOB", "lzc", ts, {{"job_id", "any"}})["payload"].value("error_code", ""), "IO_ERROR");
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
}

TEST(MultiSeamCadZoneDaemonIpcR3Test, PropertyLiveTwoDaemonCadMultiSeamBridgeZoneWeldCycleAndCrashIsolation) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b17u6_prop_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto sess_dir = base / "data" / "sessions" / "b17u6_prop", perc_dir = base / "data" / "sessions" / "perc_b17u6";
    std::filesystem::create_directories(perc_dir);
    zmq::context_t pctx(1); zmq::socket_t mock_rep(pctx, zmq::socket_type::rep); std::atomic<bool> stop_mock{false}; std::thread mock_thr;
    std::string perc_ep; bool real_started = false; const std::string perc_exe = EnvStr("ROBOTCONTROLLER_PERCEPTION_DAEMON_EXE");
#ifdef _WIN32
    PROCESS_INFORMATION pi{};
    struct PercGuard {
        std::atomic<bool>& stop; std::thread& thr; zmq::socket_t& sock; bool& started; PROCESS_INFORMATION& pi;
        void Kill() noexcept { if (started) { TerminateProcess(pi.hProcess, 1); WaitForSingleObject(pi.hProcess, 2000); CloseHandle(pi.hThread); CloseHandle(pi.hProcess); started = false; } stop.store(true, std::memory_order_release); if (thr.joinable()) thr.join(); sock.close(); }
        ~PercGuard() noexcept { Kill(); }
    } pguard{stop_mock, mock_thr, mock_rep, real_started, pi};
    if (!perc_exe.empty() && std::filesystem::exists(perc_exe)) {
        const auto ready_f = base / "perc_ready.json", stop_f = base / "perc.stop";
        std::wstring cmd = L"\"" + std::filesystem::path(perc_exe).wstring() + L"\" --rep tcp://127.0.0.1:0 --data-dir \"" + perc_dir.wstring() + L"\" --ready-file \"" + ready_f.wstring() + L"\" --stop-file \"" + stop_f.wstring() + L"\" --max-runtime-ms 120000";
        STARTUPINFOW si{}; si.cb = sizeof(si); ASSERT_TRUE(CreateProcessW(nullptr, cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi)); real_started = true;
        for (int i = 0; i < 200 && perc_ep.empty(); ++i) { if (std::filesystem::exists(ready_f)) { auto rj = nlohmann::json::parse(std::ifstream(ready_f), nullptr, false); if (rj.is_object()) perc_ep = rj.value("rep_endpoint", ""); } if (perc_ep.empty()) std::this_thread::sleep_for(std::chrono::milliseconds(15)); }
        ASSERT_FALSE(perc_ep.empty());
    }
#else
    struct PercGuard { std::atomic<bool>& stop; std::thread& thr; zmq::socket_t& sock; void Kill() noexcept { stop.store(true, std::memory_order_release); if (thr.joinable()) thr.join(); sock.close(); } ~PercGuard() noexcept { Kill(); } } pguard{stop_mock, mock_thr, mock_rep};
#endif
    if (!real_started) {
        mock_rep.set(zmq::sockopt::linger, 0); mock_rep.set(zmq::sockopt::rcvtimeo, 40); mock_rep.bind("tcp://127.0.0.1:0"); perc_ep = mock_rep.get(zmq::sockopt::last_endpoint);
        mock_thr = std::thread([&]() {
            nlohmann::json ws = nlohmann::json::object(); uint64_t seq = 0;
            while (!stop_mock.load(std::memory_order_acquire)) {
                zmq::message_t m; if (!mock_rep.recv(m, zmq::recv_flags::none)) continue;
                const auto rj = nlohmann::json::parse(m.to_string(), nullptr, false); const std::string tp = rj.value("type", ""), cid = rj.value("correlation_id", ""); const auto& pl = rj["payload"];
                if (tp == "SET_WORLD_SNAPSHOT") { ws = pl["world_snapshot"]; mock_rep.send(zmq::buffer(nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "WORLD_SNAPSHOT_ACK"}, {"correlation_id", cid}, {"ts_ms", 1}, {"payload", {{"ok", true}, {"scene_revision", ws.value("scene_revision", 1ULL)}}}}.dump()), zmq::send_flags::none); }
                else if (tp == "EXTRACT_CAD_SEAMS") {
                    const uint64_t now_ns = DefaultMonotonicNowNs(), srev = ws.value("scene_revision", 1ULL); std::array<double, 16> tbw = MakeSe3Rpy(-980, 0, 960, 0, 0, 0);
                    for (const auto& f : ws["frames"]) if (f.value("frame_id", "") == pl.value("workpiece_frame_id", "")) tbw = f["transform_parent_to_frame"].get<std::array<double, 16>>();
                    auto mk_s = [&](const char* id, double y, bool acc) {
                        std::vector<std::array<double, 3>> pw{{-18.0, y, 12.0}, {18.0, y, 12.0}}, pb;
                        for (const auto& a : pw) pb.push_back({tbw[0] * a[0] + tbw[1] * a[1] + tbw[2] * a[2] + tbw[3], tbw[4] * a[0] + tbw[5] * a[1] + tbw[6] * a[2] + tbw[7], tbw[8] * a[0] + tbw[9] * a[1] + tbw[10] * a[2] + tbw[11]});
                        return nlohmann::json{{"seam_id", id}, {"body_a", "base"}, {"body_b", "web"}, {"review_status", "proposal"}, {"joint_kind", "FILLET"}, {"dihedral_deg", 90.0}, {"length_mm", 36.0}, {"spatial_openness_deg", acc ? 78.0 : 12.0}, {"is_accessible", acc}, {"confidence", 0.92}, {"points_wp_mm", pw}, {"localized_base_mm", pb}, {"surface_normal_wp", {0.0, 0.0, 1.0}}, {"seam_tangent_wp", {1.0, 0.0, 0.0}}};
                    };
                    const std::string pid = "cadp_" + std::to_string(++seq);
                    { std::ofstream(perc_dir / "ai_predictions.jsonl", std::ios::binary | std::ios::app) << nlohmann::json{{"ts_ns", now_ns}, {"model", "cad_mesh_seam_extractor_v1"}, {"proposal_id", pid}}.dump() << "\n"; }
                    mock_rep.send(zmq::buffer(nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "CAD_SEAM_PROPOSALS"}, {"correlation_id", cid}, {"ts_ms", 1}, {"payload", {{"ok", true}, {"world_snapshot", ws}, {"cad_seam_proposals", {{"proposal_id", pid}, {"assembly_id", "gusset_box"}, {"workpiece_frame_id", pl.value("workpiece_frame_id", "")}, {"review_status", "proposal"}, {"model_id", "cad_mesh_seam_extractor_v1"}, {"model_version", "0.1.0"}, {"ts_ns", now_ns}, {"scene_revision", srev}, {"T_base_workpiece", tbw}, {"total_candidates", 3}, {"accessible_count", 2}, {"occluded_count", 1}, {"seams", nlohmann::json::array({mk_s("seam_a", -20.0, true), mk_s("seam_b", 20.0, true), mk_s("seam_occ", 0.0, false)})}}}}}}.dump()), zmq::send_flags::none);
                }
            }
        });
    }
    ControllerDaemonHost host(MakeCfg(base, "b17u6_prop", perc_ep, 1u)); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    robotcore::kinematics::PositionerConfigPod pcfg{}; nlohmann::json tcp_4p, ext_4p;
    Make4PinSamples(base / "pkgs" / "ma2010_d500_8axis.yaml", {-975.0, 25.0, 845.0}, {0.0, -0.02, 0.05}, pcfg, tcp_4p, ext_4p);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 6000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1; HomeModel(req, "ma2010_d500_8axis", ts);
    ASSERT_EQ(SendIpc(req, "CALIBRATE_EXTERNAL_ROOT_4PIN", "c4p", ts, {{"tcp_samples_base_mm", tcp_4p}, {"ext_samples_rad", ext_4p}}).value("type", ""), "EXTERNAL_ROOT_4PIN_CALIBRATED");
    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "rc", ts, {{"recipe_id", "mig_ms"}, {"wire_feed_mm_min", 6200.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 65.0}, {"preflow_ms", 2.0}, {"postflow_ms", 420.0}}).value("type", ""), "WELD_RECIPE_ACK");
    robotcore::kinematics::PositionerFkResultPod fk0{}; ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(pcfg, 0.0, 0.0, fk0, true), robotcore::kinematics::PositionerStatus::OK);
    const auto t_bw = MulSe3(fk0.world_to_faceplate, MakeSe3Rpy(10.0, 15.0, 0.0, 0.0, 0.0, 0.08));
    const std::vector<std::array<double, 3>> cad4{{0, 0, 0}, {80, 0, 0}, {0, 60, 0}, {20, 20, 30}}; std::vector<std::array<double, 3>> tcp4;
    for (const auto& c : cad4) tcp4.push_back({t_bw[0] * c[0] + t_bw[1] * c[1] + t_bw[2] * c[2] + t_bw[3], t_bw[4] * c[0] + t_bw[5] * c[1] + t_bw[6] * c[2] + t_bw[7], t_bw[8] * c[0] + t_bw[9] * c[1] + t_bw[10] * c[2] + t_bw[11]});
    ASSERT_EQ(SendIpc(req, "CALIBRATE_BASE_INDIRECT_4PT", "cb4", ts, {{"frame_id", "wp_cad"}, {"cad_points_wp_mm", cad4}, {"tcp_points_base_mm", tcp4}}).value("type", ""), "BASE_INDIRECT_CALIBRATED");

    const nlohmann::json ext_args{{"workpiece_frame_id", "wp_cad"}, {"cad_preset", "gusset_box"}, {"cad_scale", 0.30}, {"min_seam_length_mm", 8.0}};
    const auto p1 = SendIpc(req, "EXTRACT_CAD_WELD_SEAMS", "ex1", ts, ext_args);
    ASSERT_EQ(p1.value("type", ""), "CAD_SEAM_PROPOSALS_READY") << p1.dump();
    EXPECT_EQ(p1["payload"].value("review_status", ""), "proposal"); EXPECT_GE(p1["payload"].value("accessible_count", 0u), 2u); EXPECT_GE(p1["payload"].value("occluded_count", 0u), 1u);
    EXPECT_EQ(SendIpc(req, "START_JOB", "blk1", ts, {{"allow_t1_dry_run", true}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_EQ(SendIpc(req, "RESUME_JOB", "blk1r", ts, {})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_EQ(SendIpc(req, "PLAN_MULTISEAM_WELD_JOB", "blk2", ts, {{"job_id", "ms_blk"}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    ASSERT_EQ(SendIpc(req, "REVIEW_CAD_SEAM_PROPOSALS", "rej", ts, {{"proposal_id", p1["payload"].value("proposal_id", "")}, {"decision", "reject"}}).value("type", ""), "CAD_SEAM_PROPOSALS_REVIEWED");

    const auto p2 = SendIpc(req, "EXTRACT_CAD_WELD_SEAMS", "ex2", ts, ext_args); ASSERT_EQ(p2.value("type", ""), "CAD_SEAM_PROPOSALS_READY");
    std::string occ_id, acc0_id, acc1_id;
    for (const auto& s : p2["payload"]["seams"]) { if (!s.value("is_accessible", true)) occ_id = s.value("seam_id", ""); else if (s["surface_normal_wp"][2].get<double>() > 0.2) { if (acc0_id.empty()) acc0_id = s.value("seam_id", ""); else if (acc1_id.empty()) acc1_id = s.value("seam_id", ""); } }
    ASSERT_FALSE(occ_id.empty()); ASSERT_FALSE(acc1_id.empty());
    EXPECT_EQ(SendIpc(req, "REVIEW_CAD_SEAM_PROPOSALS", "dup", ts, {{"proposal_id", p2["payload"].value("proposal_id", "")}, {"decision", "accept"}, {"selected_seam_ids", {acc0_id, acc0_id}}})["payload"].value("error_code", ""), "INVALID_PAYLOAD");
    EXPECT_EQ(SendIpc(req, "REVIEW_CAD_SEAM_PROPOSALS", "occ", ts, {{"proposal_id", p2["payload"].value("proposal_id", "")}, {"decision", "accept"}, {"selected_seam_ids", {acc0_id, occ_id}}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    const auto acc = SendIpc(req, "REVIEW_CAD_SEAM_PROPOSALS", "acc", ts, {{"proposal_id", p2["payload"].value("proposal_id", "")}, {"decision", "accept"}, {"selected_seam_ids", {acc0_id, acc1_id}}});
    ASSERT_EQ(acc.value("type", ""), "CAD_SEAM_PROPOSALS_REVIEWED") << acc.dump(); EXPECT_EQ(acc["payload"].value("accepted_seam_count", 0u), 2u);

    ASSERT_EQ(SendIpc(req, "CONFIGURE_WORKSPACE_ZONES", "zb", ts, {{"cartesian_zones", nlohmann::json::array({{{"id", 9}, {"mode", "INSIDE_STOP"}, {"check_flange_and_wrist", true}, {"origin_xyz_mm", {-965.0, 40.0, 1225.0}}, {"origin_rpy_rad", {0, 0, 0}}, {"min_xyz_mm", {-250, -250, -150}}, {"max_xyz_mm", {250, 250, 150}}}})}, {"axis_zones", nlohmann::json::array()}}).value("type", ""), "WORKSPACE_ZONES_CONFIGURED");
    EXPECT_EQ(SendIpc(req, "PLAN_MULTISEAM_WELD_JOB", "pzb", ts, {{"job_id", "ms_zb"}, {"travel_speed_mm_s", 65.0}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    ASSERT_EQ(SendIpc(req, "CONFIGURE_WORKSPACE_ZONES", "zcl", ts, {{"cartesian_zones", nlohmann::json::array()}, {"axis_zones", nlohmann::json::array()}}).value("type", ""), "WORKSPACE_ZONES_CONFIGURED");
    const auto pm0 = SendIpc(req, "PLAN_MULTISEAM_WELD_JOB", "pm0", ts, {{"job_id", "ms_wv_chk"}, {"sequence_mode", "OPTIMAL_TSP"}, {"bridge_clearance_mm", 55.0}, {"standoff_mm", 22.0}, {"min_bridge_steps", 180}, {"travel_speed_mm_s", 65.0}});
    ASSERT_EQ(pm0.value("type", ""), "MULTISEAM_WELD_JOB_PLANNED") << pm0.dump();
    ASSERT_EQ(SendIpc(req, "WEAVE_CONFIG", "wvc", ts, {{"pattern", "NONE"}}).value("type", ""), "WEAVE_ACK");
    EXPECT_FALSE(SendIpc(req, "GET_MULTISEAM_CAD_ZONE_STATE", "msw", ts)["payload"].value("multiseam_armed", true));
    const auto mp = SendIpc(req, "PLAN_MULTISEAM_WELD_JOB", "pm1", ts, {{"job_id", "ms_live_01"}, {"sequence_mode", "OPTIMAL_TSP"}, {"bridge_clearance_mm", 55.0}, {"standoff_mm", 22.0}, {"min_bridge_steps", 180}, {"travel_speed_mm_s", 65.0}});
    ASSERT_EQ(mp.value("type", ""), "MULTISEAM_WELD_JOB_PLANNED") << mp.dump(); EXPECT_EQ(mp["payload"]["seam_windows"].size(), 2u);

    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "au2", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "START_JOB", "st", ts, {{"allow_t1_dry_run", false}}).value("type", ""), "JOB_STARTED");
    for (int i = 0; i < 2500; ++i) { const auto s = SendIpc(req, "GET_STATUS", "ws", ts)["payload"]; if (s.value("job_state", "") == "COMPLETED" && s.value("runner_state", "") == "IDLE") break; std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
    EXPECT_EQ(SendIpc(req, "GET_STATUS", "wsf", ts)["payload"].value("job_state", ""), "COMPLETED");

    pguard.Kill(); const auto tk0 = std::chrono::steady_clock::now();
    EXPECT_EQ(SendIpc(req, "EXTRACT_CAD_WELD_SEAMS", "dead", ts, ext_args)["payload"].value("error_code", ""), "IO_ERROR");
    EXPECT_LT((std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tk0).count()), 500.0);
    EXPECT_FALSE(SendIpc(req, "GET_MULTISEAM_CAD_ZONE_STATE", "msd", ts)["payload"].value("perception_online", true));
    EXPECT_EQ(SendIpc(req, "GET_IO_STATE", "iof", ts)["payload"].value("safety_verdict", -1), 0);
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);

    std::vector<JointStateRecord> d1; ASSERT_EQ(JointStateLogger::ReadRecordsJsonl(sess_dir / "joint_states.jsonl", d1), LogStatus::OK); ASSERT_FALSE(d1.empty());
    uint64_t arc_starts = 0, arc_stops = 0, d3_episodes = 0, d9_cnt = 0, max_skew_ns = 0; bool prev_arc = false;
    const std::filesystem::path logs[] = {sess_dir / "weld_process.jsonl", sess_dir / "operator_events.jsonl", sess_dir / "ui_events.jsonl", perc_dir / "ai_predictions.jsonl"};
    for (const auto& lp : logs) {
        std::ifstream in(lp, std::ios::binary); if (!in.is_open()) continue;
        for (std::string ln; std::getline(in, ln);) {
            if (ln.empty()) continue;
            const auto j = nlohmann::json::parse(ln, nullptr, false); ASSERT_TRUE(j.is_object());
            max_skew_ns = std::max(max_skew_ns, NearestSkewNs(d1, j.value("ts_ns", 0ULL)));
            if (lp.filename() == "weld_process.jsonl") { const bool cur_arc = j.value("arc_on", false); if (cur_arc && !prev_arc) ++d3_episodes; prev_arc = cur_arc; }
            if (lp.filename() == "operator_events.jsonl") { arc_starts += (j.value("event", "") == "weld_arc_started"); arc_stops += (j.value("event", "") == "weld_arc_stopped"); }
            d9_cnt += (lp.filename() == "ai_predictions.jsonl");
        }
    }
    EXPECT_EQ(arc_starts, 2ULL); EXPECT_GE(arc_stops, 2ULL); EXPECT_EQ(d3_episodes, 2ULL); EXPECT_GT(d9_cnt, 0ULL);
    EXPECT_LT(max_skew_ns, 1000000ULL) << "max_skew_ns=" << max_skew_ns;
}

TEST(MultiSeamCadZoneDaemonIpcR3Test, FuzzThreeHundredMalformedAndAdversarialWave6Payloads) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b17u6_fuzz_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ControllerDaemonHost host(MakeCfg(base, "b17u6_fuzz")); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1; HomeModel(req, "ma2010_d500_8axis", ts); std::mt19937_64 rng(0xB1706F00ULL); const double bad_nums[4] = {-1.0e9, 0.0, 1.0e9, 1.0e305};
    for (int i = 0; i < 300; ++i) {
        const uint64_t v = rng(); const double bn = bad_nums[(v >> 4) & 3ULL]; nlohmann::json r;
        if (v % 7ULL == 0) r = SendRaw(req, "{corrupt_w6_" + std::to_string(v));
        else if (v % 7ULL == 1) r = SendIpc(req, "CONFIGURE_WORKSPACE_ZONES", "f" + std::to_string(i), ts, (v & 8ULL) ? nlohmann::json::object() : nlohmann::json{{"axis_zones", nlohmann::json::array({{{"id", v & 511ULL}, {"mode", "INSIDE_STOP"}, {"axis_mask", 0xFFFFULL}, {"min_rad", {bn, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}}, {"max_rad", {-bn, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}}}})}});
        else if (v % 7ULL == 2) r = SendIpc(req, "CALIBRATE_EXTERNAL_ROOT_4PIN", "f" + std::to_string(i), ts, {{"joint8_samples_rad", (v & 8ULL) ? nlohmann::json("bad") : nlohmann::json::array({{bn, 0}})}});
        else if (v % 7ULL == 3) r = SendIpc(req, "EXTRACT_CAD_WELD_SEAMS", "f" + std::to_string(i), ts, {{"workpiece_frame_id", (v & 8ULL) ? "base" : "../bad"}, {"cad_scale", bn}});
        else if (v % 7ULL == 4) r = SendIpc(req, "REVIEW_CAD_SEAM_PROPOSALS", "f" + std::to_string(i), ts, {{"proposal_id", "spoof_" + std::to_string(v & 63ULL)}, {"decision", (v & 8ULL) ? "accept" : "auto"}});
        else if (v % 7ULL == 5) r = SendIpc(req, "PLAN_MULTISEAM_WELD_JOB", "f" + std::to_string(i), ts, {{"job_id", (v & 8ULL) ? "CON" : "ms_fz"}, {"min_bridge_steps", (v & 16ULL) ? 2ULL : 99999ULL}});
        else r = SendIpc(req, "JOG_RTCP_COORDINATED", "f" + std::to_string(i), ts, {{"mode", "WORKPIECE_TWIST"}, {"twist_wp_mm_rad_s", {260.0 + std::fabs(bn) * 0.001, 0, 0, 0, 0, 0}}, {"speed_scale", (v & 8ULL) ? 0.20 : 0.90}});
        ASSERT_TRUE(r.is_object()); EXPECT_EQ(r.value("type", ""), "ERROR"); if (v % 7ULL != 0) EXPECT_NE(r["payload"].value("error_code", ""), "UNSUPPORTED_COMMAND");
    }
    EXPECT_EQ(SendIpc(req, "GET_STATUS", "fzs", ts)["payload"].value("runner_state", ""), "IDLE"); EXPECT_EQ(SendIpc(req, "GET_IO_STATE", "fzi", ts)["payload"].value("safety_verdict", -1), 0);
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
}

TEST(MultiSeamCadZoneDaemonIpcR3Test, TimingWave6StatePollAndMultiSeamPlanUnderBudget) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b17u6_tim_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ControllerDaemonHost host(MakeCfg(base, "b17u6_tim")); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1; HomeModel(req, "ma2010_d500_8axis", ts); std::vector<double> us; us.reserve(150);
    for (int w = 0; w < 12; ++w) ASSERT_EQ(SendIpc(req, "GET_MULTISEAM_CAD_ZONE_STATE", "w" + std::to_string(w), ts).value("type", ""), "MULTISEAM_CAD_ZONE_STATE");
    for (int i = 0; i < 150; ++i) { const auto t0 = std::chrono::steady_clock::now(); ASSERT_EQ(SendIpc(req, "GET_MULTISEAM_CAD_ZONE_STATE", "t" + std::to_string(i), ts).value("type", ""), "MULTISEAM_CAD_ZONE_STATE"); us.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count()); }
    std::sort(us.begin(), us.end()); EXPECT_LT(us[148], 8000.0) << "p99_us=" << us[148];
    const nlohmann::json seams = nlohmann::json::array({{{"seam_id", "s0"}, {"points_wp_mm", {{-8.0, -10.0, 15.0}, {8.0, -10.0, 15.0}}}, {"surface_normal_wp", {0, 0, 1}}, {"reversible", true}}, {{"seam_id", "s1"}, {"points_wp_mm", {{8.0, 10.0, 15.0}, {-8.0, 10.0, 15.0}}}, {"surface_normal_wp", {0, 0, 1}}, {"reversible", true}}});
    const auto tp = std::chrono::steady_clock::now();
    ASSERT_EQ(SendIpc(req, "PLAN_MULTISEAM_WELD_JOB", "mp", ts, {{"job_id", "ms_tim"}, {"seams", seams}, {"bridge_clearance_mm", 20.0}, {"standoff_mm", 8.0}, {"min_bridge_steps", 20}, {"travel_speed_mm_s", 160.0}}).value("type", ""), "MULTISEAM_WELD_JOB_PLANNED");
    EXPECT_LT((std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tp).count()), 120.0); ASSERT_EQ(host.Stop(), DaemonStatus::OK);
}
