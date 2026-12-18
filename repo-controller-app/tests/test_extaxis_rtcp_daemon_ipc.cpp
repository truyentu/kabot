#include <gtest/gtest.h>
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include <nlohmann/json.hpp>
#include <robotcore/config/RobotPackageLoader.hpp>
#include <robotcore/kinematics/PositionerKinematics.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>
#include <vector>
#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif
namespace {
using namespace robotcontroller;
std::filesystem::path MakeScratchDir(const std::string& tag) {
    const auto d = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / (tag + "_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    for (const char* sub : {"packages", "jobs", "tools", "data", "pins"}) std::filesystem::create_directories(d / sub);
    return d;
}
void WritePackages(const std::filesystem::path& pkg_dir) {
    std::ofstream o8(pkg_dir / "ma2010_d500_8axis.yaml", std::ios::binary | std::ios::trunc), o6(pkg_dir / "valid_6axis_package.yaml", std::ios::binary | std::ios::trunc);
    const char* k6 = "kinematics: {convention: standard_dh, ik_solver: auto, wrist_type: spherical, tcp_xyz_mm: [0, 0, 100], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: [{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}},{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\n";
    const char* s6 = "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -3000, workspace_x_max: 3000, workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
    o8 << "name: ma2010_d500_8axis\n" << k6 << "external_axes: {base_xyz_mm: [-980, 0, 840], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 120], faceplate_rpy_deg: [0, 0, 0], joints: [{name: E1, type: rotary, origin_xyz_mm: [0, 0, 260], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], home_deg: 0, limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}},{name: E2, type: rotary, origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], home_deg: 0, limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}]}\n" << s6;
    o6 << "name: valid_6axis_package\n" << k6 << s6;
}
struct DaemonProc {
#ifdef _WIN32
    PROCESS_INFORMATION pi{}; bool started = false;
#endif
    std::filesystem::path root, ready_file, stop_file; std::string rep_ep, pub_ep;
    bool Start(const std::string& tag) {
        root = MakeScratchDir(tag); WritePackages(root / "packages"); ready_file = root / "ready.json"; stop_file = root / "stop.flag";
        { std::ofstream dp(root / "pins" / "sim_disk_probe", std::ios::binary); dp << "107374182400 53687091200\n"; }
        std::string cmd = std::string("\"") + ROBOTCONTROLLER_DAEMON_EXE + "\" --rep tcp://127.0.0.1:0 --pub tcp://127.0.0.1:0 --packages-dir \"" + (root / "packages").u8string() +
            "\" --jobs-dir \"" + (root / "jobs").u8string() + "\" --tools-dir \"" + (root / "tools").u8string() + "\" --data-root \"" + (root / "data").u8string() +
            "\" --session-id sess_b14_u6 --operator-id op_u6 --ready-file \"" + ready_file.u8string() + "\" --stop-file \"" + stop_file.u8string() +
            "\" --sim-pin-dir \"" + (root / "pins").u8string() + "\" --d1-decimation-stride 1 --cycle-sleep-us 300 --max-runtime-ms 120000";
#ifdef _WIN32
        STARTUPINFOA si{}; si.cb = sizeof(si); std::vector<char> buf(cmd.begin(), cmd.end()); buf.push_back('\0');
        if (!(started = CreateProcessA(nullptr, buf.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi) != 0)) return false;
#endif
        for (int i = 0; i < 200; ++i, std::this_thread::sleep_for(std::chrono::milliseconds(20))) {
            if (!std::filesystem::exists(ready_file)) continue;
            std::ifstream in(ready_file, std::ios::binary); const auto j = nlohmann::json::parse(in, nullptr, false);
            if (j.is_object() && j.contains("rep_endpoint") && j.contains("pub_endpoint")) { rep_ep = j["rep_endpoint"].get<std::string>(); pub_ep = j["pub_endpoint"].get<std::string>(); return true; }
        }
        return false;
    }
    int Stop() noexcept {
        { std::ofstream s(stop_file, std::ios::binary); s << "stop"; }
#ifdef _WIN32
        if (!started) return -1;
        if (WaitForSingleObject(pi.hProcess, 5000) != WAIT_OBJECT_0) TerminateProcess(pi.hProcess, 99);
        DWORD code = 99; GetExitCodeProcess(pi.hProcess, &code); CloseHandle(pi.hThread); CloseHandle(pi.hProcess); started = false; return static_cast<int>(code);
#else
        return 0;
#endif
    }
    ~DaemonProc() { (void)Stop(); }
};
struct ZmqRpc {
    zmq::context_t ctx{1}; zmq::socket_t req{ctx, zmq::socket_type::req}; int64_t seq = 0;
    explicit ZmqRpc(const std::string& ep) { req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::sndtimeo, 3000); req.set(zmq::sockopt::rcvtimeo, 3000); req.connect(ep); }
    nlohmann::json Call(const std::string& type, nlohmann::json payload = nlohmann::json::object()) {
        ++seq; return SendRaw(nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type}, {"correlation_id", "u6-" + std::to_string(seq)}, {"ts_ms", seq * 5}, {"payload", std::move(payload)}}.dump());
    }
    nlohmann::json SendRaw(const std::string& raw) { req.send(zmq::buffer(raw), zmq::send_flags::none); zmq::message_t rep; return req.recv(rep, zmq::recv_flags::none) ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json{}; }
};
std::string MakeWeldDoc(const nlohmann::json& ext_axes) {
    auto smp = [](double x, double z, bool app, bool ret) { return nlohmann::json{{"position_mm", {x, 0, z}}, {"orientation", {{"format", "xyzw"}, {"value", {1, 0, 0, 0}}}}, {"approach", app}, {"retract", ret}, {"process", {{"travel_speed_mm_s", 40.0}}}}; };
    return nlohmann::json{{"schema_version", "weld-job/0.1"}, {"job_id", "wj_ext"}, {"source_provenance", {{"project_id", "p1"}, {"scan_asset_id", "s1"}, {"scan_revision", 1}, {"producer", "cypweld"}, {"content_hash", "h1"}}},
        {"units", {{"length", "mm"}, {"angle", "rad"}, {"feed", "mm_s"}}}, {"workpiece_frame", {{"frame_id", "wp1"}, {"parent", "base"}, {"transform_parent_to_frame", {1,0,0,-970, 0,1,0,-10, 0,0,1,1220, 0,0,0,1}}}},
        {"seams", nlohmann::json::array({{{"seam_id", "sm1"}, {"review_status", "accepted"}, {"geometry", {{"type", "polyline3d"}, {"points", {{0,0,0},{20,0,0}}}}}}})},
        {"robot_requirements", {{"robot_package_id", "ma2010_d500_8axis"}, {"tcp_id", "welding_torch"}, {"external_axes", ext_axes}}},
        {"validation", {{"geometry_checked", true}, {"ik_checked", true}, {"collision_checked", true}}},
        {"torch_path", {{"status", "validated"}, {"frame_id", "wp1"}, {"samples", nlohmann::json::array({smp(0, 15, true, false), smp(0, 0, false, false), smp(20, 0, false, false), smp(20, 15, false, true)})}}}}.dump();
}
}  // namespace
TEST(ExtAxisRtcpDaemonIpcR3, Unit_CypWeldExternalAxesUnlockAndThreePhaseCalibAndRtcpLifecycle) {
    EXPECT_STREQ(ipc::ToString(ipc::RtcpJobState::EMPTY), "EMPTY");
    const auto scratch = MakeScratchDir("u6_unit_cfg"); WritePackages(scratch / "packages");
    robotcore::config::RobotPackage pkg8{}, pkg6{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage((scratch / "packages" / "ma2010_d500_8axis.yaml").u8string(), pkg8).ok);
    ASSERT_TRUE(robotcore::config::LoadRobotPackage((scratch / "packages" / "valid_6axis_package.yaml").u8string(), pkg6).ok);
    adapters::ConvertedWeldJob cj{}; auto sc6 = pkg8.safety; sc6.num_joints = 6; sc6.num_external_axes = 0;
    EXPECT_EQ(adapters::ImportCypWeldJobJson(MakeWeldDoc({"E1", "E2"}), pkg6.kinematics.name, "welding_torch", pkg6.safety, {}, true, cj), adapters::WeldJobImportStatus::ROBOT_OR_TOOL_MISMATCH);
    EXPECT_EQ(adapters::ImportCypWeldJobJson(MakeWeldDoc({"E1", "E2"}), "ma2010_d500_8axis", "welding_torch", sc6, {}, true, cj), adapters::WeldJobImportStatus::UNSUPPORTED_EXTERNAL_AXES);
    EXPECT_EQ(adapters::ImportCypWeldJobJson(MakeWeldDoc({"E1"}), "ma2010_d500_8axis", "welding_torch", pkg8.safety, {}, true, cj), adapters::WeldJobImportStatus::UNSUPPORTED_EXTERNAL_AXES);
    EXPECT_EQ(adapters::ImportCypWeldJobJson(MakeWeldDoc({"E1", "E1"}), "ma2010_d500_8axis", "welding_torch", pkg8.safety, {}, true, cj), adapters::WeldJobImportStatus::PARSE_ERROR);
    EXPECT_EQ(adapters::ImportCypWeldJobJson(MakeWeldDoc({"../bad", "E2"}), "ma2010_d500_8axis", "welding_torch", pkg8.safety, {}, true, cj), adapters::WeldJobImportStatus::PARSE_ERROR);
    EXPECT_EQ(adapters::ImportCypWeldJobJson(MakeWeldDoc({"E1", "E2"}), "ma2010_d500_8axis", "welding_torch", pkg8.safety, {}, true, cj), adapters::WeldJobImportStatus::OK);
    EXPECT_EQ(adapters::ImportCypWeldJobJson(MakeWeldDoc(nlohmann::json::array({{{"name", "E1"}, {"type", "linear"}}, {{"name", "E2"}, {"type", "rotary"}}})), "ma2010_d500_8axis", "welding_torch", pkg8.safety, {}, true, cj), adapters::WeldJobImportStatus::UNSUPPORTED_EXTERNAL_AXES);
    EXPECT_EQ(adapters::ImportCypWeldJobJson(MakeWeldDoc(nlohmann::json::array({{{"name", "E1"}, {"type", "rotary"}}, {{"name", "E2"}, {"type", "rotary"}}})), "ma2010_d500_8axis", "welding_torch", pkg8.safety, {}, true, cj), adapters::WeldJobImportStatus::OK);

    DaemonProc dm; ASSERT_TRUE(dm.Start("u6_daemon")); ZmqRpc rpc(dm.rep_ep);
    const auto cat = rpc.Call("GET_ROBOT_CATALOG"); ASSERT_EQ(cat.value("type", ""), "ROBOT_CATALOG");
    bool saw8 = false; for (const auto& m : cat["payload"]["models"]) if (m["model_id"] == "ma2010_d500_8axis" && m["num_joints"] == 8) saw8 = true;
    EXPECT_TRUE(saw8); EXPECT_FALSE(rpc.Call("GET_EXTERNAL_AXES")["payload"].value("configured", true));
    ASSERT_EQ(rpc.Call("SELECT_ROBOT_MODEL", {{"model_id", "ma2010_d500_8axis"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    EXPECT_EQ(rpc.Call("GET_ACTIVE_ROBOT")["payload"].value("num_joints", 0), 8); EXPECT_EQ(rpc.Call("GET_EXTERNAL_AXES")["payload"].value("ext_axis_count", 0), 2);
    ASSERT_EQ(rpc.Call("START_HOMING", {{"speed_scale", 0.25}}).value("type", ""), "HOMING_STATE");
    for (int w = 0; w < 300; ++w) { const auto s = rpc.Call("GET_STATUS")["payload"]; if (s.value("is_homed", false) && s.value("runner_state", "") == "IDLE") break; std::this_thread::sleep_for(std::chrono::milliseconds(15)); }
    ASSERT_TRUE(rpc.Call("GET_STATUS")["payload"].value("is_homed", false));

    ASSERT_EQ(rpc.Call("RECORD_WAYPOINT", {{"kind", "JOINT"}, {"speed_scale", 0.20}}).value("type", ""), "WAYPOINT_RECORDED");
    ASSERT_EQ(rpc.Call("SAVE_TEACH_PATH", {{"job_id", "plain_pre"}, {"clear_after_save", true}}).value("type", ""), "TEACH_PATH_SAVED");
    ASSERT_EQ(rpc.Call("LOAD_JOB", {{"job_id", "plain_pre"}}).value("type", ""), "JOB_LOADED");
    ASSERT_EQ(rpc.Call("START_JOB", {{"allow_t1_dry_run", true}}).value("type", ""), "JOB_STARTED");
    for (int w = 0; w < 100 && rpc.Call("GET_STATUS")["payload"].value("job_state", "") != "COMPLETED"; ++w) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    ASSERT_EQ(rpc.Call("GET_STATUS")["payload"].value("job_state", ""), "COMPLETED");

    ASSERT_EQ(rpc.Call("JOG_JOINT", {{"joint_idx", 6}, {"delta_rad", 0.05}, {"speed_scale", 0.15}}).value("type", ""), "JOG_JOINT_ACK");
    for (int k = 0; k < 15; ++k) { std::this_thread::sleep_for(std::chrono::milliseconds(20)); ASSERT_EQ(rpc.Call("JOG_KEEPALIVE").value("type", ""), "JOG_KEEPALIVE_ACK"); }
    ASSERT_EQ(rpc.Call("JOG_STOP").value("type", ""), "JOG_STOP_ACK");
    for (int w = 0; w < 100 && rpc.Call("GET_STATUS")["payload"].value("runner_state", "") != "IDLE"; ++w) std::this_thread::sleep_for(std::chrono::milliseconds(15));
    const auto ex_jog = rpc.Call("GET_EXTERNAL_AXES")["payload"]["axes"][0];
    EXPECT_GT(ex_jog["q_rad"].get<double>(), 0.005); EXPECT_NEAR(ex_jog["q_deg"].get<double>(), ex_jog["q_rad"].get<double>() * (180.0 / 3.14159265358979323846), 1e-6);

    ASSERT_EQ(rpc.Call("SET_POSITIONER_ANGLE", {{"e1_rad", 0.0}, {"e2_rad", 0.0}, {"speed_scale", 0.20}}).value("type", ""), "POSITIONER_ANGLE_SET");
    for (int w = 0; w < 200 && rpc.Call("GET_STATUS")["payload"].value("runner_state", "") != "IDLE"; ++w) std::this_thread::sleep_for(std::chrono::milliseconds(15));
    EXPECT_NEAR(rpc.Call("GET_EXTERNAL_AXES")["payload"]["axes"][0]["q_rad"].get<double>(), 0.0, 1e-4);

    ASSERT_EQ(rpc.Call("START_POSITIONER_CALIB", {{"phase", "POSITIONER_BASE"}}).value("type", ""), "POSITIONER_CALIB_STARTED");
    for (const auto& pt : std::vector<std::array<double, 3>>{{-980.0, 0.0, 840.0}, {-880.0, 0.0, 840.0}, {-980.0, 100.0, 840.0}})
        ASSERT_EQ(rpc.Call("RECORD_POSITIONER_POINT", {{"tcp_base_mm", pt}, {"e1_rad", 0.0}, {"e2_rad", 0.0}}).value("type", ""), "POSITIONER_POINT_RECORDED");
    ASSERT_EQ(rpc.Call("FINISH_POSITIONER_CALIB").value("type", ""), "POSITIONER_CALIB_FINISHED");
    ASSERT_EQ(rpc.Call("START_POSITIONER_CALIB", {{"phase", "WORKPIECE_FRAME"}}).value("type", ""), "POSITIONER_CALIB_STARTED");
    for (const auto& pt : std::vector<std::array<double, 3>>{{-970.0, -10.0, 1220.0}, {-850.0, -10.0, 1220.0}, {-970.0, 110.0, 1220.0}})
        ASSERT_EQ(rpc.Call("RECORD_POSITIONER_POINT", {{"tcp_base_mm", pt}, {"e1_rad", 0.0}, {"e2_rad", 0.0}}).value("type", ""), "POSITIONER_POINT_RECORDED");
    ASSERT_EQ(rpc.Call("FINISH_POSITIONER_CALIB").value("type", ""), "POSITIONER_CALIB_FINISHED");
    ASSERT_EQ(rpc.Call("START_POSITIONER_CALIB", {{"phase", "VERIFICATION"}, {"verify_tolerance_mm", 0.5}, {"verify_points", 3}}).value("type", ""), "POSITIONER_CALIB_STARTED");
    robotcore::kinematics::PositionerConfigPod pcfg{}; ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg8, pcfg));
    for (double ang : {0.0, 0.22, -0.30}) {
        robotcore::kinematics::PositionerFkResultPod fka{}; ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(pcfg, ang, -0.4 * ang, fka), robotcore::kinematics::PositionerStatus::OK);
        const auto& m = fka.world_to_faceplate; const std::array<double, 3> r{30.0, -15.0, 10.0}, pb{m[0]*r[0]+m[1]*r[1]+m[2]*r[2]+m[3], m[4]*r[0]+m[5]*r[1]+m[6]*r[2]+m[7], m[8]*r[0]+m[9]*r[1]+m[10]*r[2]+m[11]};
        ASSERT_EQ(rpc.Call("RECORD_POSITIONER_POINT", {{"tcp_base_mm", pb}, {"e1_rad", ang}, {"e2_rad", -0.4 * ang}}).value("type", ""), "POSITIONER_POINT_RECORDED");
    }
    const auto fin = rpc.Call("FINISH_POSITIONER_CALIB"); ASSERT_EQ(fin.value("type", ""), "POSITIONER_CALIB_FINISHED");
    EXPECT_TRUE(fin["payload"].value("verified", false)); EXPECT_LT(fin["payload"].value("max_verify_deviation_mm", 9.0), 0.05); EXPECT_EQ(fin["payload"].value("calib_revision", 0ULL), 3ULL);

    ASSERT_EQ(rpc.Call("SET_WELD_RECIPE", {{"recipe_id", "mig_rtcp"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 35.0}, {"preflow_ms", 2.0}, {"crater_fill_ms", 3.0}, {"postflow_ms", 3.0}, {"crater_wire_feed_mm_min", 3500.0}, {"crater_voltage_v", 17.5}}).value("type", ""), "WELD_RECIPE_ACK");
    ASSERT_EQ(rpc.Call("WEAVE_CONFIG", {{"pattern", "SINUSOIDAL"}, {"amplitude_mm", 1.2}, {"wavelength_mm", 12.0}}).value("type", ""), "WEAVE_ACK");
    const nlohmann::json stale_ws{{"schema_version", "world-snapshot/0.1"}, {"ts_ns", 1ULL}, {"scene_revision", 1ULL}, {"producer", "t"}, {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", nlohmann::json::array()}, {"obstacles", nlohmann::json::array()}};
    EXPECT_EQ(rpc.Call("PLAN_RTCP_WELD_JOB", {{"job_id", "rtcp_stale"}, {"seam_points_wp_mm", {{-15.0, 0.0, 20.0}, {15.0, 0.0, 20.0}}}, {"seam_normal_wp", {0.0, 0.0, 1.0}}, {"world_snapshot", stale_ws}})["payload"].value("error_code", ""), "PREFLIGHT_STALE");
    const uint64_t fresh_ns = rpc.Call("GET_DATAPLANE_STATE")["payload"].value("last_d1_ts_ns", 1000ULL);
    const nlohmann::json rot_ws{{"schema_version", "world-snapshot/0.1"}, {"ts_ns", fresh_ns}, {"scene_revision", 2ULL}, {"producer", "t"}, {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", nlohmann::json::array()},
        {"obstacles", nlohmann::json::array({{{"obstacle_id", "pos_clamp"}, {"frame_id", "base"}, {"kind", "fixture"}, {"center_mm", {-912.0, -10.0, 1275.0}}, {"half_extents_mm", {14.0, 40.0, 16.0}}, {"quat_wxyz", {1, 0, 0, 0}}}})}};
    const auto col_rep = rpc.Call("PLAN_RTCP_WELD_JOB", {{"job_id", "rtcp_col"}, {"seam_points_wp_mm", {{-10.0, 0.0, 10.0}, {10.0, 0.0, 10.0}}}, {"seam_normal_wp", {0.6, 0.0, 0.8}}, {"world_snapshot", rot_ws}});
    EXPECT_EQ(col_rep["payload"].value("error_code", ""), "PREFLIGHT_FAILED"); EXPECT_NE(col_rep["payload"].value("detail", "").find("OBB_COLLISION"), std::string::npos);

    ASSERT_EQ(rpc.Call("PLAN_RTCP_WELD_JOB", {{"job_id", "rtcp_weld_01"}, {"seam_points_wp_mm", {{-12.0, 0.0, 25.0}, {12.0, 0.0, 25.0}}}, {"seam_normal_wp", {0.0, 0.0, 1.0}}}).value("type", ""), "RTCP_WELD_JOB_PLANNED");
    EXPECT_EQ(rpc.Call("GET_STATUS")["payload"].value("job_state", ""), "PREFLIGHT_OK");
    ASSERT_EQ(rpc.Call("START_JOB", {{"allow_t1_dry_run", true}}).value("type", ""), "JOB_STARTED");
    EXPECT_EQ(rpc.Call("SET_WELD_RECIPE", {{"recipe_id", "busy_r"}, {"wire_feed_mm_min", 5000.0}, {"voltage_v", 20.0}, {"current_a", 150.0}, {"travel_speed_mm_s", 30.0}})["payload"].value("error_code", ""), "BUSY");
    std::this_thread::sleep_for(std::chrono::milliseconds(35));
    ASSERT_EQ(rpc.Call("PAUSE_JOB").value("type", ""), "JOB_PAUSED"); EXPECT_EQ(rpc.Call("GET_STATUS")["payload"].value("job_state", ""), "PAUSED");
    for (int w = 0; w < 100 && rpc.Call("GET_IO_STATE")["payload"].value("drive_running", true); ++w) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    ASSERT_FALSE(rpc.Call("GET_IO_STATE")["payload"].value("drive_running", true));
    const auto q_paused0 = rpc.Call("GET_JOINT_POSITIONS")["payload"]["q_rad"];
    ASSERT_EQ(rpc.Call("SET_SPEED_OVERRIDE", {{"override_pct", 0.50}}).value("type", ""), "SPEED_OVERRIDE_ACK");
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    EXPECT_EQ(rpc.Call("GET_STATUS")["payload"].value("job_state", ""), "PAUSED");
    EXPECT_NEAR(rpc.Call("GET_JOINT_POSITIONS")["payload"]["q_rad"][0].get<double>(), q_paused0[0].get<double>(), 1e-9);
    ASSERT_EQ(rpc.Call("SET_SPEED_OVERRIDE", {{"override_pct", 1.0}}).value("type", ""), "SPEED_OVERRIDE_ACK");
    ASSERT_EQ(rpc.Call("RESUME_JOB").value("type", ""), "JOB_RESUMED");
    for (int w = 0; w < 400; ++w) {
        EXPECT_FALSE(rpc.Call("GET_WELD_STATE")["payload"].value("arc_on", true));
        const auto st = rpc.Call("GET_STATUS")["payload"]; if (st.value("job_state", "") == "COMPLETED" && st.value("runner_state", "") == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    ASSERT_EQ(rpc.Call("GET_STATUS")["payload"].value("job_state", ""), "COMPLETED");

    ASSERT_EQ(rpc.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    EXPECT_EQ(rpc.Call("SET_POSITIONER_ANGLE", {{"e1_rad", 0.0}, {"e2_rad", 0.0}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    ASSERT_EQ(rpc.Call("START_JOB", {{"allow_t1_dry_run", false}}).value("type", ""), "JOB_STARTED");
    ASSERT_EQ(rpc.Call("WELD_ARC_STOP").value("type", ""), "WELD_STATE");
    std::this_thread::sleep_for(std::chrono::milliseconds(25)); EXPECT_FALSE(rpc.Call("GET_WELD_STATE")["payload"].value("arc_on", true));
    ASSERT_EQ(rpc.Call("STOP_JOB").value("type", ""), "JOB_STOPPED");
    for (int w = 0; w < 150 && rpc.Call("GET_STATUS")["payload"].value("runner_state", "") != "IDLE"; ++w) std::this_thread::sleep_for(std::chrono::milliseconds(15));
    EXPECT_EQ(rpc.Call("GET_STATUS")["payload"].value("job_state", ""), "STOPPED");

    ASSERT_EQ(rpc.Call("START_JOB", {{"allow_t1_dry_run", false}}).value("type", ""), "JOB_STARTED");
    bool saw_arc = false; for (int w = 0; w < 400; ++w) { if (rpc.Call("GET_WELD_STATE")["payload"].value("arc_on", false)) { saw_arc = true; break; } std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
    ASSERT_TRUE(saw_arc);
    ASSERT_EQ(rpc.Call("SET_SPEED_OVERRIDE", {{"override_pct", 0.0}}).value("type", ""), "SPEED_OVERRIDE_ACK");
    for (int w = 0; w < 100 && rpc.Call("GET_WELD_STATE")["payload"].value("weld_state", "") != "FAULT_LATCHED"; ++w) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    EXPECT_EQ(rpc.Call("GET_WELD_STATE")["payload"].value("fault_code", ""), "FEED_HOLD_ABORT");
    for (int w = 0; w < 150 && rpc.Call("GET_STATUS")["payload"].value("runner_state", "") != "IDLE"; ++w) std::this_thread::sleep_for(std::chrono::milliseconds(15));
    EXPECT_DOUBLE_EQ(rpc.Call("GET_STATUS")["payload"].value("speed_override", 1.0), 0.0);
    ASSERT_EQ(rpc.Call("SET_SPEED_OVERRIDE", {{"override_pct", 1.0}}).value("type", ""), "SPEED_OVERRIDE_ACK");
    ASSERT_EQ(rpc.Call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}}).value("type", ""), "FAULT_ACKNOWLEDGED");
    ASSERT_EQ(rpc.Call("START_JOB", {{"allow_t1_dry_run", false}}).value("type", ""), "JOB_STARTED");
    for (int w = 0; w < 500; ++w) { const auto st = rpc.Call("GET_STATUS")["payload"]; if (st.value("job_state", "") == "COMPLETED" && st.value("runner_state", "") == "IDLE" && rpc.Call("GET_WELD_STATE")["payload"].value("weld_state", "") == "IDLE") break; std::this_thread::sleep_for(std::chrono::milliseconds(15)); }
    EXPECT_EQ(rpc.Call("GET_STATUS")["payload"].value("job_state", ""), "COMPLETED"); EXPECT_EQ(dm.Stop(), 0);
}
TEST(ExtAxisRtcpDaemonIpcR3, Property_CurvedMultiNormalRtcpOverIpcMovesExternalAxesAndPreservesZeroSkew) {
    DaemonProc dm; ASSERT_TRUE(dm.Start("u6_prop")); ZmqRpc rpc(dm.rep_ep);
    ASSERT_EQ(rpc.Call("SELECT_ROBOT_MODEL", {{"model_id", "ma2010_d500_8axis"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(rpc.Call("START_HOMING", {{"speed_scale", 0.25}}).value("type", ""), "HOMING_STATE");
    for (int w = 0; w < 300 && !rpc.Call("GET_STATUS")["payload"].value("is_homed", false); ++w) std::this_thread::sleep_for(std::chrono::milliseconds(15));
    ASSERT_EQ(rpc.Call("SET_WELD_RECIPE", {{"recipe_id", "mig_curve"}, {"wire_feed_mm_min", 5800.0}, {"voltage_v", 20.5}, {"current_a", 175.0}, {"travel_speed_mm_s", 32.0}}).value("type", ""), "WELD_RECIPE_ACK");
    const nlohmann::json c_pts{{-20.0, -5.0, 20.0}, {0.0, 4.0, 22.0}, {20.0, -4.0, 20.0}};
    const nlohmann::json c_nrm{{-0.15, -0.15, std::sqrt(1.0 - 0.045)}, {-0.26, 0.0, std::sqrt(1.0 - 0.0676)}, {-0.18, 0.18, std::sqrt(1.0 - 0.0648)}};
    const auto pl = rpc.Call("PLAN_RTCP_WELD_JOB", {{"job_id", "rtcp_curved"}, {"seam_points_wp_mm", c_pts}, {"seam_normal_wp", c_nrm[0]}, {"point_normals_wp", c_nrm}});
    ASSERT_EQ(pl.value("type", ""), "RTCP_WELD_JOB_PLANNED"); EXPECT_LT(pl["payload"].value("max_gravity_residual_deg", 9.0), 0.05);
    ASSERT_EQ(rpc.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(rpc.Call("START_JOB", {{"allow_t1_dry_run", false}}).value("type", ""), "JOB_STARTED");
    double min_e2 = 1e9, max_e2 = -1e9;
    for (int w = 0; w < 500; ++w) {
        const auto ex = rpc.Call("GET_EXTERNAL_AXES")["payload"];
        if (ex["axes"].size() == 2u) { const double e2 = ex["axes"][1]["q_rad"].get<double>(); min_e2 = std::min(min_e2, e2); max_e2 = std::max(max_e2, e2); }
        const auto st = rpc.Call("GET_STATUS")["payload"]; if (st.value("job_state", "") == "COMPLETED" && st.value("runner_state", "") == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    EXPECT_GT(max_e2 - min_e2, 0.30); EXPECT_EQ(dm.Stop(), 0);
    const auto sdir = dm.root / "data" / "sessions" / "sess_b14_u6"; std::vector<uint64_t> d1; std::string ln;
    for (std::ifstream in(sdir / "joint_states.jsonl", std::ios::binary); std::getline(in, ln);) if (!ln.empty()) d1.push_back(nlohmann::json::parse(ln, nullptr, false).value("ts_ns", 0ULL));
    ASSERT_FALSE(d1.empty());
    for (const char* f : {"weld_process.jsonl", "operator_events.jsonl", "ui_events.jsonl"}) {
        for (std::ifstream in(sdir / f, std::ios::binary); std::getline(in, ln);) {
            if (ln.empty()) continue;
            const uint64_t t = nlohmann::json::parse(ln, nullptr, false).value("ts_ns", 0ULL); const auto it = std::lower_bound(d1.begin(), d1.end(), t);
            EXPECT_LT(std::min(it != d1.end() ? (*it - t) : UINT64_MAX, it != d1.begin() ? (t - *(it - 1)) : UINT64_MAX), 1000000ULL) << f;
        }
    }
}
TEST(ExtAxisRtcpDaemonIpcR3, Fuzz_MalformedAndAdversarialPositionerRtcpPayloadsFailClosedWithoutCrash) {
    DaemonProc dm; ASSERT_TRUE(dm.Start("u6_fuzz")); ZmqRpc rpc(dm.rep_ep);
    std::filesystem::create_directories(dm.root / "tools" / "positioner" / "ma2010_d500_8axis");
    { std::ofstream bad(dm.root / "tools" / "positioner" / "ma2010_d500_8axis" / "positioner_calib_rev_000001.json", std::ios::binary); bad << "{corrupt_json"; }
    ASSERT_EQ(rpc.Call("SELECT_ROBOT_MODEL", {{"model_id", "ma2010_d500_8axis"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    EXPECT_EQ(rpc.Call("GET_EXTERNAL_AXES")["payload"].value("calib_state", ""), "CALIB_ERROR");
    EXPECT_EQ(rpc.Call("START_POSITIONER_CALIB", {{"phase", "POSITIONER_BASE"}})["payload"].value("error_code", ""), "IO_ERROR");
    ASSERT_EQ(rpc.Call("SELECT_ROBOT_MODEL", {{"model_id", "valid_6axis_package"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    uint64_t st = 0xB1406F00ULL; auto rng = [&]() { st ^= st >> 12; st ^= st << 25; st ^= st >> 27; return st * 2685821657736338717ULL; };
    for (int i = 0; i < 250; ++i) {
        const uint64_t m = rng() % 6ULL; nlohmann::json rep;
        if (m == 0ULL) rep = rpc.SendRaw("{\"schema_version\":\"ipc/1.0\",\"type\":\"SET_POSITIONER_ANGLE\",\"correlation_id\":\"f\",\"ts_ms\":1,\"payload\":{\"e1_deg\":10}}");
        else if (m == 1ULL) rep = rpc.Call("JOG_JOINT", {{"joint_idx", static_cast<int>(rng() % 16ULL) - 3}, {"delta_rad", 99.0}, {"speed_scale", 2.5}});
        else if (m == 2ULL) rep = rpc.Call("START_POSITIONER_CALIB", {{"phase", (i % 2 == 0) ? "BOGUS" : "VERIFICATION"}, {"verify_tolerance_mm", -5.0}});
        else if (m == 3ULL) rep = rpc.Call("RECORD_POSITIONER_POINT", {{"tcp_base_mm", {1e9, 0.0, 0.0}}});
        else if (m == 4ULL) rep = rpc.Call("PLAN_RTCP_WELD_JOB", {{"job_id", (i % 2 == 0) ? "../bad" : "CON"}, {"seam_points_wp_mm", {{0,0,0}}}, {"seam_normal_wp", {0,0,0}}});
        else rep = rpc.Call("FINISH_POSITIONER_CALIB");
        ASSERT_FALSE(rep.is_discarded()); EXPECT_EQ(rep.value("type", ""), "ERROR");
    }
    EXPECT_EQ(rpc.Call("GET_STATUS").value("type", ""), "STATUS"); EXPECT_EQ(dm.Stop(), 0);
}
TEST(ExtAxisRtcpDaemonIpcR3, Timing_GetExternalAxesRttP50P99AndPlanRtcpRttWithinBudget) {
    DaemonProc dm; ASSERT_TRUE(dm.Start("u6_timing")); ZmqRpc rpc(dm.rep_ep);
    ASSERT_EQ(rpc.Call("SELECT_ROBOT_MODEL", {{"model_id", "ma2010_d500_8axis"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(rpc.Call("START_HOMING", {{"speed_scale", 0.25}}).value("type", ""), "HOMING_STATE");
    for (int w = 0; w < 300; ++w) { const auto s = rpc.Call("GET_STATUS")["payload"]; if (s.value("is_homed", false) && s.value("runner_state", "") == "IDLE") break; std::this_thread::sleep_for(std::chrono::milliseconds(15)); }
    for (int w = 0; w < 12; ++w) ASSERT_EQ(rpc.Call("GET_EXTERNAL_AXES").value("type", ""), "EXTERNAL_AXES_STATE");
    std::vector<double> rtts; rtts.reserve(200);
    for (int i = 0; i < 200; ++i) {
        const auto t0 = std::chrono::steady_clock::now(); ASSERT_EQ(rpc.Call("GET_EXTERNAL_AXES").value("type", ""), "EXTERNAL_AXES_STATE");
        rtts.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    }
    std::sort(rtts.begin(), rtts.end()); const auto p0 = std::chrono::steady_clock::now();
    ASSERT_EQ(rpc.Call("PLAN_RTCP_WELD_JOB", {{"job_id", "rtcp_tim"}, {"seam_points_wp_mm", {{-10.0, 0.0, 20.0}, {10.0, 0.0, 20.0}}}, {"seam_normal_wp", {0.0, 0.0, 1.0}}}).value("type", ""), "RTCP_WELD_JOB_PLANNED");
    const double plan_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - p0).count();
    std::cout << "U6_EXTAXES_P50_MS=" << rtts[100] << " U6_EXTAXES_P99_MS=" << rtts[198] << " U6_PLAN_RTCP_MS=" << plan_ms << std::endl;
    EXPECT_LT(rtts[100], 5.0); EXPECT_LT(rtts[198], 20.0); EXPECT_LT(plan_ms, 50.0); EXPECT_EQ(dm.Stop(), 0);
}
