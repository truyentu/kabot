#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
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
std::array<double, 16> Mul4(const std::array<double, 16>& a, const std::array<double, 16>& b) { std::array<double, 16> c{}; for (int r = 0; r < 4; ++r) for (int k = 0; k < 4; ++k) c[4 * r + k] = a[4 * r] * b[k] + a[4 * r + 1] * b[4 + k] + a[4 * r + 2] * b[8 + k] + a[4 * r + 3] * b[12 + k]; return c; }
std::array<double, 16> InvSe3(const std::array<double, 16>& t) { std::array<double, 16> o{t[0], t[4], t[8], 0, t[1], t[5], t[9], 0, t[2], t[6], t[10], 0, 0, 0, 0, 1}; o[3] = -(o[0] * t[3] + o[1] * t[7] + o[2] * t[11]); o[7] = -(o[4] * t[3] + o[5] * t[7] + o[6] * t[11]); o[11] = -(o[8] * t[3] + o[9] * t[7] + o[10] * t[11]); return o; }
std::array<double, 16> MakeSe3Rpy(double x, double y, double z, double r, double p, double yw) { const double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p), cy = std::cos(yw), sy = std::sin(yw); return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x, sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y, -sp, cp * sr, cp * cr, z, 0, 0, 0, 1}; }
void WriteWorkcellFixtures(const std::filesystem::path& dir) {
    std::filesystem::create_directories(dir);
    std::filesystem::copy_file(std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml", dir / "ma2010_analytical.yaml", std::filesystem::copy_options::overwrite_existing);
    const char* sfx = "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -3000, workspace_x_max: 3000, workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
    std::ofstream(dir / "ma2010_d500_8axis.yaml", std::ios::binary | std::ios::trunc)
        << "name: ma2010_d500_8axis\nkinematics: {convention: standard_dh, ik_solver: auto, wrist_type: spherical, tcp_xyz_mm: [0, 0, 100], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: [{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}},{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\n"
        << "external_axes: {base_xyz_mm: [-980, 0, 840], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 120], faceplate_rpy_deg: [0, 0, 0], joints: [{name: E1, type: rotary, origin_xyz_mm: [0, 0, 260], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], home_deg: 0, limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}},{name: E2, type: rotary, origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], home_deg: 0, limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}]}\n" << sfx;
    std::ofstream(dir / "ur10e_d500_8axis.yaml", std::ios::binary | std::ios::trunc)
        << "name: ur10e_d500_8axis\nkinematics: {convention: standard_dh, ik_solver: auto, wrist_type: offset, tcp_xyz_mm: [0, 0, 120], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -75, 95, -110, -90, 0], joints: [{name: j1, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 180.7, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 120, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1800}},{name: j2, revolute: true, dh: {a_mm: -612.7, alpha_deg: 0, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 120, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1800}},{name: j3, revolute: true, dh: {a_mm: -571.55, alpha_deg: 0, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 180, max_acceleration_deg_s2: 400, max_jerk_deg_s3: 2400}},{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 174.15, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 180, max_acceleration_deg_s2: 450, max_jerk_deg_s3: 2700}},{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 119.85, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 180, max_acceleration_deg_s2: 450, max_jerk_deg_s3: 2700}},{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 116.55, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 180, max_acceleration_deg_s2: 500, max_jerk_deg_s3: 3000}}]}\n"
        << "external_axes: {base_xyz_mm: [-720, 0, 220], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 80], faceplate_rpy_deg: [0, 0, 0], joints: [{name: E1, type: rotary, origin_xyz_mm: [0, 0, 180], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], home_deg: 0, limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}},{name: E2, type: rotary, origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], home_deg: 0, limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}]}\n" << sfx;
}
ControllerDaemonConfig MakeCfg(const std::filesystem::path& base, const std::string& sid, const std::string& perc_ep = "", uint32_t stride = 10u) {
    WriteWorkcellFixtures(base / "pkgs"); std::filesystem::create_directories(base / "jobs");
    ControllerDaemonConfig c{}; c.rep_endpoint = "tcp://127.0.0.1:0"; c.pub_endpoint = "tcp://127.0.0.1:0"; c.perception_rep_endpoint = perc_ep;
    c.perception_timeout_ms = 420; c.packages_dir = base / "pkgs"; c.jobs_dir = base / "jobs"; c.data_root = base / "data";
    c.session_id = sid; c.cycle_sleep_us = 300; c.d1_decimation_stride = stride; c.disk_probe_fn = &HealthyDisk; return c;
}
void HomeModel(zmq::socket_t& req, const char* model_id, int64_t& ts) {
    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "sel", ts, {{"model_id", model_id}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(SendIpc(req, "START_HOMING", "hm", ts, {{"speed_scale", 0.25}}).value("type", ""), "HOMING_STATE");
    for (int i = 0; i < 1500; ++i) { const auto s = SendIpc(req, "GET_STATUS", "hs", ts)["payload"]; if (s.value("is_homed", false) && s.value("runner_state", "") == "IDLE") return; std::this_thread::sleep_for(std::chrono::milliseconds(8)); }
    FAIL() << "Homing timed out";
}
uint64_t NearestSkewNs(const std::vector<JointStateRecord>& d1, uint64_t ts) {
    auto it = std::lower_bound(d1.begin(), d1.end(), ts, [](const JointStateRecord& r, uint64_t t) { return r.ts_ns < t; });
    uint64_t b = UINT64_MAX; if (it != d1.end()) b = std::min(b, it->ts_ns - ts); if (it != d1.begin()) b = std::min(b, ts - std::prev(it)->ts_ns); return b;
}
std::string EnvStr(const char* n) {
#ifdef _WIN32
    char* v = nullptr; std::size_t l = 0; if (_dupenv_s(&v, &l, n) == 0 && v != nullptr) { std::string s(v); std::free(v); return s; } return {};
#else
    const char* v = std::getenv(n); return v ? std::string(v) : std::string{};
#endif
}
}  // namespace
TEST(Workcell6dDaemonIpcR3Test, UnitCalibration6dHandEyeAndModeSafetyGates) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b16u6_unit_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ControllerDaemonHost host(MakeCfg(base, "b16u6_unit")); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    robotcore::config::RobotPackage pkg{}; ASSERT_TRUE(robotcore::config::LoadRobotPackage((base / "pkgs" / "ma2010_analytical.yaml").u8string(), pkg).ok);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1;
    EXPECT_EQ(SendIpc(req, "GET_WORKCELL_6D_STATE", "w0", ts).value("type", ""), "WORKCELL_6D_STATE");
    EXPECT_EQ(SendIpc(req, "GET_HAND_EYE_STATE", "h0", ts).value("type", ""), "HAND_EYE_STATE");
    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "m0", ts, {{"model_id", "ma2010_analytical"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    EXPECT_EQ(SendIpc(req, "CALIBRATE_HAND_EYE", "unh", ts, {{"T_sensor_target_seq", nlohmann::json::array()}})["payload"].value("error_code", ""), "NOT_READY");
    HomeModel(req, "ma2010_analytical", ts);
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "au", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    for (const char* cmd : {"CALIBRATE_TCP_ORIENTATION_ABC", "CALIBRATE_BASE_INDIRECT_4PT", "CALIBRATE_HAND_EYE"})
        EXPECT_EQ(SendIpc(req, cmd, "mf", ts, {})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "t1", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    const auto q_ref = SendIpc(req, "GET_JOINT_POSITIONS", "jp0", ts)["payload"]["q_rad"].get<std::array<double, 6>>();
    const std::array<double, 3> rpy_true{0.10, -0.14, 0.22}, tcp_xyz = pkg.safety.tcp_xyz_mm, ups_xyz{12.5, -8.0, 145.0};
    auto solve_shift = [&](const std::array<double, 3>& xyz, double sx, double sy) {
        robotcore::kinematics::FkTransform fk_ref{}; EXPECT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q_ref, xyz, rpy_true, fk_ref));
        auto tgt = fk_ref; tgt[3] -= sx * fk_ref[0] + sy * fk_ref[1]; tgt[7] -= sx * fk_ref[4] + sy * fk_ref[5]; tgt[11] -= sx * fk_ref[8] + sy * fk_ref[9];
        robotcore::kinematics::PieperIkSolutionSet sset{}; robotcore::kinematics::PieperIkSolution best{};
        EXPECT_EQ(robotcore::kinematics::SolvePieperIk6(pkg.kinematics, tgt, xyz, rpy_true, sset), robotcore::kinematics::PieperIkStatus::OK);
        EXPECT_EQ(robotcore::kinematics::SelectNearestPieperSolution(sset, q_ref, best), robotcore::kinematics::PieperIkStatus::OK); return best.q;
    };
    const auto q_nx = solve_shift(tcp_xyz, -45.0, 0.0), q_ny = solve_shift(tcp_xyz, 0.0, -45.0);
    const std::string act_tcp = SendIpc(req, "GET_ACTIVE_ROBOT", "gar", ts)["payload"].value("tcp_id", "");
    EXPECT_EQ(SendIpc(req, "CALIBRATE_TCP_ORIENTATION_ABC", "qlim", ts, {{"tcp_id", "t_lim"}, {"q_ref_rad", {9.0, 0, 0, 0, 0, 0}}, {"q_negx_rad", q_nx}, {"q_negy_rad", q_ny}})["payload"].value("error_code", ""), "INVALID_PAYLOAD");
    EXPECT_EQ(SendIpc(req, "CALIBRATE_TCP_ORIENTATION_ABC", "ovw", ts, {{"tcp_id", act_tcp}, {"q_ref_rad", q_ref}, {"q_negx_rad", q_nx}, {"q_negy_rad", q_ny}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    const auto abc_rep = SendIpc(req, "CALIBRATE_TCP_ORIENTATION_ABC", "abc", ts, {{"tcp_id", "torch_abc_6d"}, {"q_ref_rad", q_ref}, {"q_negx_rad", q_nx}, {"q_negy_rad", q_ny}});
    ASSERT_EQ(abc_rep.value("type", ""), "TCP_ORIENTATION_ABC_CALIBRATED") << abc_rep.dump();
    EXPECT_NEAR(abc_rep["payload"]["tcp_rpy_rad"][2].get<double>(), rpy_true[2], 1.0e-4);
    ASSERT_EQ(SendIpc(req, "UPSERT_TOOL", "ups", ts, {{"tcp_id", "torch_ups_abc"}, {"frame_id", "base"}, {"description", "ups"}, {"tcp_xyz_mm", ups_xyz}, {"tcp_rpy_rad", {0, 0, 0}}}).value("type", ""), "TOOL_SAVED");
    const auto abc_ups = SendIpc(req, "CALIBRATE_TCP_ORIENTATION_ABC", "abcu", ts, {{"tcp_id", "torch_ups_abc"}, {"q_ref_rad", q_ref}, {"q_negx_rad", solve_shift(ups_xyz, -45.0, 0.0)}, {"q_negy_rad", solve_shift(ups_xyz, 0.0, -45.0)}});
    ASSERT_EQ(abc_ups.value("type", ""), "TCP_ORIENTATION_ABC_CALIBRATED") << abc_ups.dump();
    EXPECT_NEAR(abc_ups["payload"]["preserved_tcp_xyz_mm"][0].get<double>(), 12.5, 1.0e-6); EXPECT_NEAR(abc_ups["payload"]["tcp_rpy_rad"][2].get<double>(), rpy_true[2], 1.0e-4);
    EXPECT_TRUE(SendIpc(req, "GET_TOOL_LIST", "gtl", ts).dump().find("torch_ups_abc") != std::string::npos);
    EXPECT_EQ(SendIpc(req, "SELECT_ACTIVE_TOOL", "sat", ts, {{"tcp_id", "torch_abc_6d"}}).value("type", ""), "ERROR");
    const auto t_bw = MakeSe3Rpy(620.0, -120.0, 410.0, 0.05, -0.04, 0.20);
    const std::vector<std::array<double, 3>> cad_pts{{0, 0, 0}, {120, 0, 0}, {0, 90, 0}, {40, 35, 45}};
    std::vector<std::array<double, 3>> tcp_pts; for (const auto& c : cad_pts) tcp_pts.push_back({t_bw[0] * c[0] + t_bw[1] * c[1] + t_bw[2] * c[2] + t_bw[3], t_bw[4] * c[0] + t_bw[5] * c[1] + t_bw[6] * c[2] + t_bw[7], t_bw[8] * c[0] + t_bw[9] * c[1] + t_bw[10] * c[2] + t_bw[11]});
    const auto b4_rep = SendIpc(req, "CALIBRATE_BASE_INDIRECT_4PT", "b4", ts, {{"frame_id", "wp_kabsch"}, {"cad_points_wp_mm", cad_pts}, {"tcp_points_base_mm", tcp_pts}});
    ASSERT_EQ(b4_rep.value("type", ""), "BASE_INDIRECT_CALIBRATED") << b4_rep.dump();
    EXPECT_LT(b4_rep["payload"].value("rms_error_mm", 99.0), 1.0e-3);
    const auto x_true = MakeSe3Rpy(24.0, -16.0, 92.0, 0.08, -0.11, 0.19), t_bt = MakeSe3Rpy(880.0, 40.0, 520.0, -0.1, 0.12, 0.3);
    const std::vector<std::array<double, 6>> he_qs{{0.0, -0.35, 0.60, 0.0, -1.10, 0.0}, {0.28, -0.25, 0.50, 0.45, -0.85, -0.50}, {-0.30, -0.42, 0.72, -0.50, -0.95, 0.60}, {0.18, -0.18, 0.42, -0.35, -0.65, 0.90}, {-0.22, -0.30, 0.58, 0.60, -1.20, -0.80}};
    std::vector<std::array<double, 16>> b_seq; for (const auto& q : he_qs) { robotcore::kinematics::FkTransform a{}; ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q, {0, 0, 0}, {0, 0, 0}, a)); b_seq.push_back(Mul4(InvSe3(Mul4(a, x_true)), t_bt)); }
    const auto he_rep = SendIpc(req, "CALIBRATE_HAND_EYE", "he", ts, {{"sensor_id", "laser_he_01"}, {"joint_samples_rad", he_qs}, {"T_sensor_target_seq", b_seq}});
    ASSERT_EQ(he_rep.value("type", ""), "HAND_EYE_CALIBRATED") << he_rep.dump();
    EXPECT_LT(he_rep["payload"].value("rms_residual_mm", 99.0), 0.25);
    EXPECT_TRUE(SendIpc(req, "GET_HAND_EYE_STATE", "hes", ts)["payload"].value("calibrated", false));
    const auto bad_sdir = base / "jobs" / "tools" / "sensors" / "ma2010_d500_8axis"; std::filesystem::create_directories(bad_sdir);
    { std::ofstream(bad_sdir / "sensor_calib_rev_000001.json", std::ios::binary) << "{corrupt"; }
    HomeModel(req, "ma2010_d500_8axis", ts);
    EXPECT_EQ(SendIpc(req, "CALIBRATE_HAND_EYE", "hec", ts, {{"sensor_id", "s"}, {"joint_samples_rad", he_qs}, {"T_sensor_target_seq", b_seq}})["payload"].value("error_code", ""), "IO_ERROR");
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
}
TEST(Workcell6dDaemonIpcR3Test, PropertyLiveTwoDaemon6dLocateReviewCollisionDpRtcpAndCrashIsolation) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b16u6_prop_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto sess_dir = base / "data" / "sessions" / "b16u6_prop", perc_dir = base / "data" / "sessions" / "perc_b16u6";
    std::filesystem::create_directories(perc_dir);
    zmq::context_t pctx(1); zmq::socket_t mock_rep(pctx, zmq::socket_type::rep); std::atomic<bool> stop_mock{false}; std::thread mock_thr;
    std::string perc_ep; bool real_started = false; const std::string perc_exe = EnvStr("ROBOTCONTROLLER_PERCEPTION_DAEMON_EXE");
#ifdef _WIN32
    PROCESS_INFORMATION pi{};
#endif
    struct PercCleanup {
        std::atomic<bool>& stop; std::thread& thr; zmq::socket_t& sock; bool& started;
#ifdef _WIN32
        PROCESS_INFORMATION& pi;
#endif
        void Run() noexcept {
#ifdef _WIN32
            if (started) { TerminateProcess(pi.hProcess, 1); WaitForSingleObject(pi.hProcess, 2000); CloseHandle(pi.hThread); CloseHandle(pi.hProcess); started = false; }
#endif
            stop.store(true, std::memory_order_release); if (thr.joinable()) thr.join(); sock.close();
        }
        ~PercCleanup() noexcept { Run(); }
    } perc_cleanup{stop_mock, mock_thr, mock_rep, real_started
#ifdef _WIN32
        , pi
#endif
    };
#ifdef _WIN32
    if (!perc_exe.empty() && std::filesystem::exists(perc_exe)) {
        const auto ready_f = base / "perc_ready.json", stop_f = base / "perc.stop";
        std::wstring cmd = L"\"" + std::filesystem::path(perc_exe).wstring() + L"\" --rep tcp://127.0.0.1:0 --data-dir \"" + perc_dir.wstring() + L"\" --ready-file \"" + ready_f.wstring() + L"\" --stop-file \"" + stop_f.wstring() + L"\" --max-runtime-ms 120000";
        STARTUPINFOW si{}; si.cb = sizeof(si); ASSERT_TRUE(CreateProcessW(nullptr, cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi)); real_started = true;
        for (int i = 0; i < 200 && perc_ep.empty(); ++i) { if (std::filesystem::exists(ready_f)) { auto rj = nlohmann::json::parse(std::ifstream(ready_f), nullptr, false); if (rj.is_object()) perc_ep = rj.value("rep_endpoint", ""); } if (perc_ep.empty()) std::this_thread::sleep_for(std::chrono::milliseconds(15)); }
        ASSERT_FALSE(perc_ep.empty());
    }
#endif
    if (!real_started) {
        mock_rep.set(zmq::sockopt::linger, 0); mock_rep.set(zmq::sockopt::rcvtimeo, 40); mock_rep.bind("tcp://127.0.0.1:0"); perc_ep = mock_rep.get(zmq::sockopt::last_endpoint);
        mock_thr = std::thread([&]() {
            nlohmann::json ws = nlohmann::json::object(); uint64_t seq = 0; std::string cal_id = "uncalibrated";
            while (!stop_mock.load(std::memory_order_acquire)) {
                zmq::message_t m; if (!mock_rep.recv(m, zmq::recv_flags::none)) continue;
                const auto rj = nlohmann::json::parse(m.to_string(), nullptr, false); const std::string tp = rj.value("type", ""), cid = rj.value("correlation_id", ""); const auto& pl = rj["payload"];
                if (tp == "SET_SENSOR_CALIBRATION") { cal_id = pl.value("calibration_id", "s"); mock_rep.send(zmq::buffer(nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "SENSOR_CALIBRATION_ACK"}, {"correlation_id", cid}, {"ts_ms", 1}, {"payload", {{"ok", true}, {"calibration_id", cal_id}, {"revision", 1}, {"T_flange_sensor", pl["T_flange_sensor"]}}}}.dump()), zmq::send_flags::none); }
                else if (tp == "SET_WORLD_SNAPSHOT") { ws = pl["world_snapshot"]; mock_rep.send(zmq::buffer(nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "WORLD_SNAPSHOT_ACK"}, {"correlation_id", cid}, {"ts_ms", 1}, {"payload", {{"ok", true}, {"scene_revision", ws.value("scene_revision", 1ULL)}}}}.dump()), zmq::send_flags::none); }
                else if (tp == "LOCATE_WORKPIECE_6D") {
                    const uint64_t now_ns = DefaultMonotonicNowNs(), srev = ws.value("scene_revision", 1ULL); std::array<double, 16> tbw{1, 0, 0, 900, 0, 1, 0, 0, 0, 0, 1, 700, 0, 0, 0, 1};
                    for (const auto& f : ws["frames"]) if (f.value("frame_id", "") == pl.value("workpiece_frame_id", "")) tbw = f["transform_parent_to_frame"].get<std::array<double, 16>>();
                    const auto off = pl.value("synthetic_offset_xyz_mm", std::array<double, 3>{0, 0, 0}), rpy = pl.value("synthetic_offset_rpy_deg", std::array<double, 3>{0, 0, 0});
                    constexpr double kD = 3.14159265358979323846 / 180.0; const auto loc = Mul4(tbw, MakeSe3Rpy(off[0], off[1], off[2], rpy[0] * kD, rpy[1] * kD, rpy[2] * kD));
                    nlohmann::json ref = pl.value("reference_seam_wp_mm", nlohmann::json::array({{15.0, 0.0, 0.0}, {65.0, 0.0, 0.0}})), lbase = nlohmann::json::array();
                    for (const auto& p : ref) { const auto a = p.get<std::array<double, 3>>(); lbase.push_back({loc[0] * a[0] + loc[1] * a[1] + loc[2] * a[2] + loc[3], loc[4] * a[0] + loc[5] * a[1] + loc[6] * a[2] + loc[7], loc[8] * a[0] + loc[9] * a[1] + loc[10] * a[2] + loc[11]}); }
                    { std::ofstream(perc_dir / "ai_predictions.jsonl", std::ios::binary | std::ios::app) << nlohmann::json{{"ts_ns", now_ns}, {"model", "cad_point_to_plane_icp_v1"}, {"proposal_id", "prop_6d_" + std::to_string(++seq)}}.dump() << "\n"; }
                    mock_rep.send(zmq::buffer(nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "WORKPIECE_POSE_PROPOSAL"}, {"correlation_id", cid}, {"ts_ms", 1}, {"payload", {{"ok", true}, {"world_snapshot", ws}, {"workpiece_pose_proposal", {{"proposal_id", "prop_6d_" + std::to_string(seq)}, {"workpiece_frame_id", pl.value("workpiece_frame_id", "")}, {"review_status", "proposal"}, {"model_id", "cad_point_to_plane_icp_v1"}, {"model_version", "0.7.0"}, {"ts_ns", now_ns}, {"scene_revision", srev}, {"sensor_calibration_id", cal_id}, {"T_base_workpiece", loc}, {"rms_residual_mm", 0.09}, {"inlier_ratio", 0.84}, {"confidence", 0.94}, {"seam_points_wp_mm", ref}, {"localized_seam_base_mm", lbase}}}}}}.dump()), zmq::send_flags::none);
                }
            }
        });
    }
    ControllerDaemonHost host(MakeCfg(base, "b16u6_prop", perc_ep, 1u)); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 5000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1; HomeModel(req, "ma2010_analytical", ts);
    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "rc", ts, {{"recipe_id", "mig_6d"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 90.0}, {"preflow_ms", 2.0}, {"postflow_ms", 2.0}}).value("type", ""), "WELD_RECIPE_ACK");
    const auto hp = SendIpc(req, "GET_JOINT_POSITIONS", "hp0", ts)["payload"]["tcp_xyz_mm"].get<std::array<double, 3>>();
    const std::vector<std::array<double, 3>> cad4{{0, 0, 0}, {100, 0, 0}, {0, 80, 0}, {30, 30, 40}};
    std::vector<std::array<double, 3>> tcp4; for (const auto& c : cad4) tcp4.push_back({hp[0] - 55.0 + c[0], hp[1] + 10.0 + c[1], hp[2] - 80.0 + c[2]});
    ASSERT_EQ(SendIpc(req, "CALIBRATE_BASE_INDIRECT_4PT", "cb4", ts, {{"frame_id", "wp_6d"}, {"cad_points_wp_mm", cad4}, {"tcp_points_base_mm", tcp4}}).value("type", ""), "BASE_INDIRECT_CALIBRATED");
    robotcore::config::RobotPackage pkg6{}; ASSERT_TRUE(robotcore::config::LoadRobotPackage((base / "pkgs" / "ma2010_analytical.yaml").u8string(), pkg6).ok);
    const auto x_s = MakeSe3Rpy(20.0, -10.0, 85.0, 0.05, -0.08, 0.12), t_t = MakeSe3Rpy(850.0, 20.0, 500.0, 0.0, 0.1, -0.2);
    const std::vector<std::array<double, 6>> qs{{0.0, -0.35, 0.60, 0.0, -1.10, 0.0}, {0.25, -0.25, 0.50, 0.40, -0.85, -0.45}, {-0.28, -0.40, 0.70, -0.45, -0.95, 0.55}, {0.16, -0.20, 0.45, -0.30, -0.70, 0.85}, {-0.20, -0.32, 0.56, 0.55, -1.15, -0.75}};
    std::vector<std::array<double, 16>> bs; for (const auto& q : qs) { robotcore::kinematics::FkTransform a{}; ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg6.kinematics, q, {0, 0, 0}, {0, 0, 0}, a)); bs.push_back(Mul4(InvSe3(Mul4(a, x_s)), t_t)); }
    const auto he_ack = SendIpc(req, "CALIBRATE_HAND_EYE", "che", ts, {{"sensor_id", "laser_he_01"}, {"joint_samples_rad", qs}, {"T_sensor_target_seq", bs}});
    ASSERT_EQ(he_ack.value("type", ""), "HAND_EYE_CALIBRATED") << he_ack.dump(); EXPECT_TRUE(he_ack["payload"].value("synced_to_perception", false));
    const nlohmann::json loc_args{{"workpiece_frame_id", "wp_6d"}, {"synthetic_offset_xyz_mm", {35.0, -22.0, 0.0}}, {"synthetic_offset_rpy_deg", {0.0, 0.0, 12.0}}, {"specular_outlier_ratio", 0.20}, {"reference_seam_wp_mm", {{15.0, 0.0, 0.0}, {55.0, 0.0, 0.0}}}};
    const auto p1 = SendIpc(req, "LOCATE_WORKPIECE_6D", "loc1", ts, loc_args); ASSERT_EQ(p1.value("type", ""), "WORKPIECE_POSE_PROPOSAL_READY") << p1.dump();
    EXPECT_EQ(p1["payload"].value("review_status", ""), "proposal");
    EXPECT_EQ(SendIpc(req, "START_JOB", "blk", ts, {{"allow_t1_dry_run", true}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    ASSERT_EQ(SendIpc(req, "REVIEW_WORKPIECE_POSE", "rej", ts, {{"proposal_id", p1["payload"].value("proposal_id", "")}, {"decision", "reject"}}).value("type", ""), "WORKPIECE_POSE_REVIEWED");
    const uint64_t rev_before = SendIpc(req, "GET_CALIBRATION_STATE", "gc0", ts)["payload"].value("frame_revision", 0ULL);
    auto col_args = loc_args; col_args["fixture_obstacles"] = nlohmann::json::array({{{"obstacle_id", "clamp_block"}, {"frame_id", "wp_6d"}, {"kind", "fixture"}, {"center_mm", {35.0, 0.0, 10.0}}, {"half_extents_mm", {25.0, 25.0, 25.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}}});
    const auto p_col = SendIpc(req, "LOCATE_WORKPIECE_6D", "locc", ts, col_args); ASSERT_EQ(p_col.value("type", ""), "WORKPIECE_POSE_PROPOSAL_READY");
    EXPECT_EQ(SendIpc(req, "REVIEW_WORKPIECE_POSE", "accc", ts, {{"proposal_id", p_col["payload"].value("proposal_id", "")}, {"decision", "accept"}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_EQ(SendIpc(req, "GET_CALIBRATION_STATE", "gc1", ts)["payload"].value("frame_revision", 0ULL), rev_before);
    const auto p2 = SendIpc(req, "LOCATE_WORKPIECE_6D", "loc2", ts, loc_args); ASSERT_EQ(p2.value("type", ""), "WORKPIECE_POSE_PROPOSAL_READY");
    const auto acc = SendIpc(req, "REVIEW_WORKPIECE_POSE", "acc2", ts, {{"proposal_id", p2["payload"].value("proposal_id", "")}, {"decision", "accept"}});
    ASSERT_EQ(acc.value("type", ""), "WORKPIECE_POSE_REVIEWED") << acc.dump(); EXPECT_GT(acc["payload"].value("frame_revision", 0ULL), rev_before);
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "au2", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "START_JOB", "st2", ts, {{"allow_t1_dry_run", false}}).value("type", ""), "JOB_STARTED");
    for (int i = 0; i < 1500; ++i) { const auto s = SendIpc(req, "GET_STATUS", "ws", ts)["payload"]; if (s.value("job_state", "") == "COMPLETED" && s.value("runner_state", "") == "IDLE") break; std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
    EXPECT_EQ(SendIpc(req, "GET_STATUS", "wsf", ts)["payload"].value("job_state", ""), "COMPLETED");
    HomeModel(req, "ma2010_d500_8axis", ts);
    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "rc8", ts, {{"recipe_id", "mig_dp"}, {"wire_feed_mm_min", 6200.0}, {"voltage_v", 21.5}, {"current_a", 185.0}, {"travel_speed_mm_s", 40.0}, {"preflow_ms", 2.0}, {"postflow_ms", 2.0}}).value("type", ""), "WELD_RECIPE_ACK");
    const auto dp_rep = SendIpc(req, "OPTIMIZE_RTCP_WELD_JOB", "dp1", ts, {{"job_id", "dp_job_8ax"}, {"seam_points_wp_mm", {{-16.0, 0.0, 12.0}, {16.0, 0.0, 12.0}}}, {"seam_normal_wp", {0.30, 0.0, std::sqrt(1.0 - 0.09)}}, {"travel_speed_mm_s", 40.0}});
    ASSERT_EQ(dp_rep.value("type", ""), "DP_RTCP_WELD_JOB_OPTIMIZED") << dp_rep.dump(); EXPECT_LT(dp_rep["payload"].value("max_knot_gravity_deg", 99.0), 2.0);
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "au8", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "START_JOB", "st8", ts, {{"allow_t1_dry_run", false}}).value("type", ""), "JOB_STARTED");
    for (int i = 0; i < 1500; ++i) { const auto s = SendIpc(req, "GET_STATUS", "rs", ts)["payload"]; if (s.value("job_state", "") == "COMPLETED" && s.value("runner_state", "") == "IDLE") break; std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
    EXPECT_EQ(SendIpc(req, "GET_STATUS", "rsf", ts)["payload"].value("job_state", ""), "COMPLETED");
    HomeModel(req, "ur10e_d500_8axis", ts);
    const auto cobot_dp = SendIpc(req, "OPTIMIZE_RTCP_WELD_JOB", "dpc", ts, {{"job_id", "dp_cobot"}, {"seam_points_wp_mm", {{-14.0, 0.0, 10.0}, {14.0, 0.0, 10.0}}}, {"seam_normal_wp", {0.0, 0.0, 1.0}}, {"travel_speed_mm_s", 30.0}});
    ASSERT_EQ(cobot_dp.value("type", ""), "DP_RTCP_WELD_JOB_OPTIMIZED") << cobot_dp.dump(); EXPECT_TRUE(cobot_dp["payload"].value("used_numerical_ik", false));
    perc_cleanup.Run();
    HomeModel(req, "ma2010_analytical", ts);
    EXPECT_EQ(SendIpc(req, "LOCATE_WORKPIECE_6D", "dead", ts, loc_args)["payload"].value("error_code", ""), "IO_ERROR");
    const auto wdead = SendIpc(req, "GET_WORKCELL_6D_STATE", "wdead", ts)["payload"];
    EXPECT_FALSE(wdead.value("perception_online", true)); EXPECT_FALSE(wdead.value("hand_eye_synced", true));
    EXPECT_EQ(SendIpc(req, "GET_IO_STATE", "iof", ts)["payload"].value("safety_verdict", -1), 0);
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
    std::vector<JointStateRecord> d1; ASSERT_EQ(JointStateLogger::ReadRecordsJsonl(sess_dir / "joint_states.jsonl", d1), LogStatus::OK); ASSERT_FALSE(d1.empty());
    uint64_t d3_cnt = 0, d7_cnt = 0, d9_cnt = 0, max_skew_ns = 0;
    const std::filesystem::path logs[] = {sess_dir / "weld_process.jsonl", sess_dir / "operator_events.jsonl", sess_dir / "ui_events.jsonl", sess_dir / "safety_events.jsonl", perc_dir / "ai_predictions.jsonl"};
    for (const auto& lp : logs) {
        std::ifstream in(lp, std::ios::binary); if (!in.is_open()) continue;
        for (std::string ln; std::getline(in, ln);) {
            if (ln.empty()) continue;
            const auto j = nlohmann::json::parse(ln, nullptr, false); ASSERT_TRUE(j.is_object());
            max_skew_ns = std::max(max_skew_ns, NearestSkewNs(d1, j.value("ts_ns", 0ULL)));
            d3_cnt += (lp.filename() == "weld_process.jsonl"); d7_cnt += (lp.filename() == "operator_events.jsonl"); d9_cnt += (lp.filename() == "ai_predictions.jsonl");
        }
    }
    EXPECT_GT(d3_cnt, 0ULL); EXPECT_GT(d7_cnt, 4ULL); EXPECT_GT(d9_cnt, 0ULL);
    EXPECT_LT(max_skew_ns, 1000000ULL) << "max_skew_ns=" << max_skew_ns << " real_perc=" << (perc_exe.empty() ? 0 : 1);
}
TEST(Workcell6dDaemonIpcR3Test, FuzzThreeHundredMalformedAndAdversarialWorkcellPayloads) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b16u6_fuzz_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ControllerDaemonHost host(MakeCfg(base, "b16u6_fuzz")); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1; HomeModel(req, "ma2010_d500_8axis", ts); std::mt19937_64 rng(0xB1606F022ULL);
    for (int i = 0; i < 300; ++i) {
        const uint64_t v = rng(); nlohmann::json r;
        switch (v % 7ULL) {
            case 0: r = SendRaw(req, "{corrupt_w6d_" + std::to_string(v)); break;
            case 1: r = SendIpc(req, "CALIBRATE_TCP_ORIENTATION_ABC", "f" + std::to_string(i), ts, {{"tcp_id", "../bad"}, {"q_ref_rad", {0, 0, 0, 0, 0, 0}}}); break;
            case 2: r = SendIpc(req, "CALIBRATE_BASE_INDIRECT_4PT", "f" + std::to_string(i), ts, {{"frame_id", "base"}, {"cad_points_wp_mm", {{0, 0, 0}}}}); break;
            case 3: r = SendIpc(req, "CALIBRATE_HAND_EYE", "f" + std::to_string(i), ts, {{"sensor_id", "s1"}, {"T_sensor_target_seq", nlohmann::json::array({{1, 0, 0}})}}); break;
            case 4: r = SendIpc(req, "LOCATE_WORKPIECE_6D", "f" + std::to_string(i), ts, {{"workpiece_frame_id", (v & 8ULL) ? "base" : "missing_wp"}, {"cad_length_mm", -5.0}}); break;
            case 5: r = SendIpc(req, "REVIEW_WORKPIECE_POSE", "f" + std::to_string(i), ts, {{"proposal_id", "spoof"}, {"decision", (v & 8ULL) ? "accept" : "auto_approve"}}); break;
            default: r = SendIpc(req, "OPTIMIZE_RTCP_WELD_JOB", "f" + std::to_string(i), ts, {{"job_id", "dp_bad"}, {"seam_normal_wp", {0, 0, 0}}, {"seam_points_wp_mm", {{0, 0, 0}}}}); break;
        }
        ASSERT_TRUE(r.is_object()); EXPECT_EQ(r.value("type", ""), "ERROR");
    }
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
}
TEST(Workcell6dDaemonIpcR3Test, TimingWorkcellStatePollAndDpOptimizeUnderBudget) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b16u6_tim_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ControllerDaemonHost host(MakeCfg(base, "b16u6_tim")); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1; HomeModel(req, "ma2010_d500_8axis", ts); std::vector<double> us; us.reserve(150);
    for (int w = 0; w < 12; ++w) ASSERT_EQ(SendIpc(req, "GET_WORKCELL_6D_STATE", "w" + std::to_string(w), ts).value("type", ""), "WORKCELL_6D_STATE");
    for (int i = 0; i < 150; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(SendIpc(req, "GET_WORKCELL_6D_STATE", "t" + std::to_string(i), ts).value("type", ""), "WORKCELL_6D_STATE");
        us.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
    }
    std::sort(us.begin(), us.end()); EXPECT_LT(us[148], 8000.0) << "p99_us=" << us[148];
    const auto t_dp = std::chrono::steady_clock::now();
    ASSERT_EQ(SendIpc(req, "OPTIMIZE_RTCP_WELD_JOB", "tdp", ts, {{"job_id", "dp_tim"}, {"seam_points_wp_mm", {{-12.0, 0.0, 12.0}, {12.0, 0.0, 12.0}}}, {"seam_normal_wp", {0.0, 0.0, 1.0}}, {"travel_speed_mm_s", 90.0}}).value("type", ""), "DP_RTCP_WELD_JOB_OPTIMIZED");
    EXPECT_LT((std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_dp).count()), 120.0);
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
}
