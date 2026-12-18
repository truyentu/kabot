#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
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
using namespace robotcontroller::dataplane; using namespace robotcontroller::ipc;
nlohmann::json SendRaw(zmq::socket_t& req, const std::string& raw) { req.send(zmq::buffer(raw), zmq::send_flags::none); zmq::message_t rep; return req.recv(rep, zmq::recv_flags::none) ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json::object(); }
nlohmann::json SendIpc(zmq::socket_t& req, const std::string& type, const std::string& cid, int64_t& ts, nlohmann::json payload = nlohmann::json::object()) { return SendRaw(req, nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type}, {"correlation_id", cid}, {"ts_ms", ts++}, {"payload", payload.is_null() ? nlohmann::json::object() : std::move(payload)}}.dump()); }
DiskSpaceSample HealthyDisk(const std::filesystem::path&) noexcept { return {100ULL << 30, 60ULL << 30, true}; }
std::array<double, 16> MakeSe3Rpy(double x, double y, double z, double r, double p, double yw) { const double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p), cy = std::cos(yw), sy = std::sin(yw); return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x, sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y, -sp, cp * sr, cp * cr, z, 0, 0, 0, 1}; }
std::array<double, 16> MulSe3(const std::array<double, 16>& a, const std::array<double, 16>& b) { std::array<double, 16> c{}; for (std::size_t r = 0; r < 4u; ++r) for (std::size_t k = 0; k < 4u; ++k) c[r * 4u + k] = a[r * 4u] * b[k] + a[r * 4u + 1u] * b[4u + k] + a[r * 4u + 2u] * b[8u + k] + a[r * 4u + 3u] * b[12u + k]; return c; }
void Make4PinSamples(const std::filesystem::path& yaml, const std::array<double, 3>& bxyz, const std::array<double, 3>& brpy, robotcore::kinematics::PositionerConfigPod& pcfg, nlohmann::json& tcp_s, nlohmann::json& ext_s) {
    robotcore::config::RobotPackage pkg8{}; ASSERT_TRUE(robotcore::config::LoadRobotPackage(yaml.u8string(), pkg8).ok); ASSERT_TRUE(robotcontroller::planning::BuildPositionerConfigFromPackage(pkg8, pcfg)); pcfg.base_xyz_mm = bxyz; pcfg.base_rpy_rad = brpy; tcp_s = nlohmann::json::array(); ext_s = nlohmann::json::array();
    for (const auto& ep : std::array<std::array<double, 2>, 5>{{{0.0, 0.0}, {0.35, 0.70}, {-0.32, -0.80}, {0.28, 1.85}, {-0.25, -1.90}}}) { robotcore::kinematics::PositionerFkResultPod fk{}; ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(pcfg, ep[0], ep[1], fk, true), robotcore::kinematics::PositionerStatus::OK); const auto& m = fk.world_to_faceplate; tcp_s.push_back({m[0] * 110.0 - m[1] * 45.0 + m[2] * 35.0 + m[3], m[4] * 110.0 - m[5] * 45.0 + m[6] * 35.0 + m[7], m[8] * 110.0 - m[9] * 45.0 + m[10] * 35.0 + m[11]}); ext_s.push_back({ep[0], ep[1]}); }
}
void WriteFixtures(const std::filesystem::path& dir) {
    std::filesystem::create_directories(dir); std::filesystem::copy_file(std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml", dir / "ma2010_analytical.yaml", std::filesystem::copy_options::overwrite_existing);
    std::ofstream(dir / "ma2010_d500_8axis.yaml", std::ios::binary | std::ios::trunc)
        << "name: ma2010_d500_8axis\nkinematics: {convention: standard_dh, ik_solver: auto, wrist_type: spherical, tcp_xyz_mm: [0, 0, 100], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: [{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}},{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\n"
        << "external_axes: {base_xyz_mm: [-980, 0, 840], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 120], faceplate_rpy_deg: [0, 0, 0], joints: [{name: E1, type: rotary, origin_xyz_mm: [0, 0, 260], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], home_deg: 0, limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}},{name: E2, type: rotary, origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], home_deg: 0, limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}]}\n"
        << "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -3000, workspace_x_max: 3000, workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
}
ControllerDaemonConfig MakeCfg(const std::filesystem::path& base, const std::string& sid, const std::string& perc_ep = "", uint32_t stride = 10u) {
    WriteFixtures(base / "pkgs"); std::filesystem::create_directories(base / "jobs"); std::filesystem::create_directories(base / "pins"); ControllerDaemonConfig c{}; c.rep_endpoint = c.pub_endpoint = "tcp://127.0.0.1:0"; c.perception_rep_endpoint = perc_ep; c.perception_timeout_ms = 220;
    c.packages_dir = base / "pkgs"; c.jobs_dir = base / "jobs"; c.data_root = base / "data"; c.sim_pin_dir = base / "pins"; c.session_id = sid; c.cycle_sleep_us = 300; c.d1_decimation_stride = stride; c.disk_probe_fn = &HealthyDisk; return c;
}
void HomeModel(zmq::socket_t& req, const char* mid, int64_t& ts) { ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "sel", ts, {{"model_id", mid}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK"); ASSERT_EQ(SendIpc(req, "START_HOMING", "hm", ts, {{"speed_scale", 0.25}}).value("type", ""), "HOMING_STATE"); for (int i = 0; i < 1500; ++i) { const auto s = SendIpc(req, "GET_STATUS", "hs", ts)["payload"]; if (s.value("is_homed", false) && s.value("runner_state", "") == "IDLE") return; std::this_thread::sleep_for(std::chrono::milliseconds(8)); } FAIL() << "Homing timed out"; }
void WaitIdle(zmq::socket_t& req, int64_t& ts) { for (int i = 0; i < 1500; ++i) { if (SendIpc(req, "GET_STATUS", "wi", ts)["payload"].value("runner_state", "") == "IDLE" && SendIpc(req, "GET_WELD_STATE", "ww", ts)["payload"].value("weld_state", "IDLE") == "IDLE") return; std::this_thread::sleep_for(std::chrono::milliseconds(8)); } FAIL() << "Motion idle timeout"; }
uint64_t NearestSkewNs(const std::vector<JointStateRecord>& d1, uint64_t ts) { auto it = std::lower_bound(d1.begin(), d1.end(), ts, [](const JointStateRecord& r, uint64_t t) { return r.ts_ns < t; }); uint64_t b = UINT64_MAX; if (it != d1.end()) b = std::min(b, it->ts_ns - ts); if (it != d1.begin()) b = std::min(b, ts - std::prev(it)->ts_ns); return b; }
std::string EnvStr(const char* n) {
#ifdef _WIN32
    char* v = nullptr; std::size_t l = 0; if (_dupenv_s(&v, &l, n) == 0 && v != nullptr) { std::string s(v); std::free(v); return s; } return {};
#else
    const char* v = std::getenv(n); return v ? std::string(v) : std::string{};
#endif
}
nlohmann::json BuildCypDoc(zmq::socket_t& req, const std::filesystem::path& jobs_dir, int64_t& ts, std::array<double, 3>& out_hm) {
    EXPECT_TRUE(SendIpc(req, "RECORD_WAYPOINT", "sdw", ts, {{"kind", "CARTESIAN"}, {"speed_scale", 0.25}})["payload"].value("ok", false));
    EXPECT_TRUE(SendIpc(req, "SAVE_TEACH_PATH", "sds", ts, {{"job_id", "seed_d01"}, {"clear_after_save", true}})["payload"].value("ok", false));
    robotcontroller::jobs::WaypointJob seed{}; EXPECT_EQ(robotcontroller::jobs::JobManager::ReadJobFromFile(jobs_dir / "seed_d01.json", seed), robotcontroller::jobs::JobStatus::OK);
    out_hm = seed.waypoints.front().pos_mm; const auto hq = seed.waypoints.front().quat_wxyz; const double c = 0.70710678118654752440, s = -0.70710678118654752440;
    const double qw = c * hq[0] - s * hq[3], qx = c * hq[1] - s * hq[2], qy = c * hq[2] + s * hq[1], qz = c * hq[3] + s * hq[0];
    auto smp = [&](double x, double z, bool ap, bool rt) { return nlohmann::json{{"position_mm", {x, 0.0, z}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}}, {"approach", ap}, {"retract", rt}, {"process", {{"travel_speed_mm_s", 40.0}}}}; };
    return {{"schema_version", "weld-job/0.1"}, {"job_id", "cyp_debt01"}, {"source_provenance", {{"project_id", "p1"}, {"scan_asset_id", "s1"}, {"scan_revision", 1}, {"producer", "cypweld"}, {"producer_version", "0.1.0"}, {"content_hash", "sha256:b18"}}},
            {"units", {{"length", "mm"}, {"angle", "rad"}, {"feed", "mm_s"}}}, {"workpiece_frame", {{"frame_id", "wp_d01"}, {"parent", "base"}, {"transform_parent_to_frame", {0.0, -1.0, 0.0, out_hm[0], 1.0, 0.0, 0.0, out_hm[1], 0.0, 0.0, 1.0, out_hm[2], 0.0, 0.0, 0.0, 1.0}}}},
            {"seams", nlohmann::json::array({{{"seam_id", "sm1"}, {"review_status", "accepted"}, {"geometry", {{"type", "polyline3d"}, {"frame_id", "wp_d01"}, {"points", {{0.0, 0.0, 0.0}, {20.0, 0.0, 0.0}}}}}}})},
            {"torch_path", {{"status", "proposal"}, {"frame_id", "wp_d01"}, {"samples", nlohmann::json::array({smp(0.0, 10.0, true, false), smp(0.0, 0.0, false, false), smp(20.0, 0.0, false, false), smp(20.0, 10.0, false, true)})}}},
            {"robot_requirements", {{"tcp_id", seed.tcp_id}, {"robot_package_id", seed.robot_name}, {"external_axes", nlohmann::json::array()}}}, {"validation", {{"geometry_checked", true}, {"ik_checked", false}, {"collision_checked", false}}}};
}
}  // namespace
TEST(SplineCellIpcAndDebt01R3Test, UnitDebt01ThreeFormZonePreflightPayloadAutExtAndSupportBundleGates) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b18u6_unit_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ControllerDaemonHost host(MakeCfg(base, "b18u6_unit")); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 5000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1; HomeModel(req, "ma2010_analytical", ts);
    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "rc0", ts, {{"recipe_id", "mig_d01"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 175.0}, {"travel_speed_mm_s", 40.0}}).value("type", ""), "WELD_RECIPE_ACK");
    std::array<double, 3> hp{}; const auto cyp_doc = BuildCypDoc(req, base / "jobs", ts, hp); const std::string cyp_raw = cyp_doc.dump();
    { std::ofstream(base / "jobs" / "cyp_debt01.json", std::ios::binary | std::ios::trunc) << cyp_raw; }
    const nlohmann::json cz_blk = nlohmann::json::array({{{"id", 2}, {"mode", "INSIDE_STOP"}, {"check_flange_and_wrist", true}, {"origin_xyz_mm", {hp[0], hp[1] + 18.0, hp[2]}}, {"origin_rpy_rad", {0, 0, 0}}, {"min_xyz_mm", {-30, -10, -30}}, {"max_xyz_mm", {30, 30, 30}}}});
    ASSERT_EQ(SendIpc(req, "CONFIGURE_WORKSPACE_ZONES", "czb", ts, {{"cartesian_zones", cz_blk}, {"axis_zones", nlohmann::json::array()}}).value("type", ""), "WORKSPACE_ZONES_CONFIGURED");
    for (const auto& r : {SendIpc(req, "IMPORT_WELD_JOB", "im1", ts, {{"job_id", "cyp_debt01"}}), SendIpc(req, "IMPORT_WELD_JOB", "im2", ts, {{"weld_job", cyp_doc}}), SendIpc(req, "IMPORT_WELD_JOB", "im3", ts, {{"weld_job_json", cyp_raw}})}) {
        EXPECT_EQ(r["payload"].value("error_code", ""), "PREFLIGHT_FAILED"); EXPECT_NE(r["payload"].value("detail", "").find("zone_violation:"), std::string::npos);
    }
    EXPECT_FALSE(SendIpc(req, "GET_WELD_STATE", "ws0", ts)["payload"].value("has_weld_job", true));
    ASSERT_EQ(SendIpc(req, "CONFIGURE_WORKSPACE_ZONES", "cz0", ts, {{"cartesian_zones", nlohmann::json::array()}, {"axis_zones", nlohmann::json::array()}}).value("type", ""), "WORKSPACE_ZONES_CONFIGURED");
    ASSERT_EQ(SendIpc(req, "IMPORT_WELD_JOB", "im_ok", ts, {{"job_id", "cyp_debt01"}}).value("type", ""), "WELD_JOB_IMPORTED");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "au", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    EXPECT_EQ(SendIpc(req, "CONFIGURE_TOOL_PAYLOAD", "pmf", ts, {{"mass_kg", 4.0}, {"cog_xyz_mm", {0, 0, 80}}, {"principal_inertia_kgm2", {0.04, 0.04, 0.02}}, {"load_verified", true}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "t1", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    const auto pu = SendIpc(req, "CONFIGURE_TOOL_PAYLOAD", "puv", ts, {{"mass_kg", 5.0}, {"cog_xyz_mm", {0, 0, 80}}, {"principal_inertia_kgm2", {0.04, 0.04, 0.02}}, {"load_verified", false}});
    ASSERT_EQ(pu.value("type", ""), "TOOL_PAYLOAD_CONFIGURED"); EXPECT_FALSE(pu["payload"].value("payload_gate_ok", true));
    EXPECT_EQ(SendIpc(req, "JOG_JOINT", "jpl", ts, {{"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.15}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_EQ(SendIpc(req, "CONFIGURE_TOOL_PAYLOAD", "pov", ts, {{"mass_kg", 19.0}, {"cog_xyz_mm", {0, 0, 180}}, {"principal_inertia_kgm2", {0.2, 0.2, 0.1}}, {"load_verified", true}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    const auto pv = SendIpc(req, "CONFIGURE_TOOL_PAYLOAD", "pvk", ts, {{"mass_kg", 8.5}, {"cog_xyz_mm", {0, 0, 120}}, {"principal_inertia_kgm2", {0.08, 0.08, 0.04}}, {"load_verified", true}});
    ASSERT_EQ(pv.value("type", ""), "TOOL_PAYLOAD_CONFIGURED"); EXPECT_TRUE(pv["payload"].value("payload_gate_ok", false)); EXPECT_LT(pv["payload"].value("velocity_scale", 1.0), 0.99);
    ASSERT_EQ(SendIpc(req, "IMPORT_WELD_JOB", "im_ext", ts, {{"job_id", "cyp_debt01"}}).value("type", ""), "WELD_JOB_IMPORTED");
    const auto ae_ship = SendIpc(req, "CONFIGURE_AUT_EXT_CELL", "aes", ts, {{"aut_ext_enabled", true}, {"move_enable_input_index", 1025}, {"check_move_enable", true}, {"allowlist", nlohmann::json::array({{{"pgno", 3}, {"job_id", "cyp_debt01"}}})}});
    ASSERT_EQ(ae_ship.value("type", ""), "AUT_EXT_CELL_CONFIGURED"); EXPECT_EQ(ae_ship["payload"].value("aut_ext_fault_code", ""), "SHIPPING_1025_MOVE_ENABLE_BLOCKED");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "au2", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    EXPECT_EQ(SendIpc(req, "START_JOB", "s_ship", ts, {{"allow_t1_dry_run", false}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "t1b", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "CONFIGURE_AUT_EXT_CELL", "aeok", ts, {{"user_saf_closed", false}, {"aut_ext_enabled", true}, {"move_enable_input_index", 101}, {"pgno_type", "BINARY"}, {"pgno_length", 8}, {"pgno_parity", "EVEN"}, {"allowlist", nlohmann::json::array({{{"pgno", 3}, {"job_id", "cyp_debt01"}}})}}).value("type", ""), "AUT_EXT_CELL_CONFIGURED");
    EXPECT_EQ(SendIpc(req, "CONFIGURE_AUT_EXT_CELL", "aebad", ts, {{"user_saf_closed", true}, {"pgno_length", 0}})["payload"].value("error_code", ""), "INVALID_PAYLOAD");
    EXPECT_FALSE(SendIpc(req, "GET_WAVE7_CELL_SPLINE_STATE", "w7u", ts)["payload"].value("user_saf_closed", true));
    ASSERT_EQ(SendIpc(req, "JOG_JOINT", "jt1ok", ts, {{"joint_idx", 0}, {"delta_rad", 0.0}, {"speed_scale", 0.15}}).value("type", ""), "JOG_JOINT_ACK"); WaitIdle(req, ts);
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "au3", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    EXPECT_EQ(SendIpc(req, "START_JOB", "usaf_open", ts, {{"allow_t1_dry_run", false}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    ASSERT_EQ(SendIpc(req, "STEP_AUT_EXT_PLC_IO", "plc0", ts, {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true}, {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false}, {"ext_start", false}, {"pgno_bits", 0}}).value("type", ""), "AUT_EXT_PLC_STEPPED");
    ASSERT_TRUE(SendIpc(req, "STEP_AUT_EXT_PLC_IO", "plc1", ts, {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true}, {"drives_on", true}, {"conf_mess", true}, {"pgno_valid", false}, {"ext_start", false}, {"pgno_bits", 0}})["payload"].value("pgno_req", false));
    ASSERT_TRUE(SendIpc(req, "STEP_AUT_EXT_PLC_IO", "plc2", ts, {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true}, {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", true}, {"ext_start", true}, {"pgno_bits", 3}, {"pgno_parity_bit", false}})["payload"].value("start_triggered", false));
    EXPECT_FALSE(SendIpc(req, "STEP_AUT_EXT_PLC_IO", "plc_cut", ts, {{"user_saf_closed", false}, {"move_enable", true}, {"drives_off_n", true}, {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false}, {"ext_start", false}, {"pgno_bits", 0}})["payload"].value("pro_act", true)); WaitIdle(req, ts);
    ASSERT_TRUE(SendIpc(req, "STEP_AUT_EXT_PLC_IO", "plc3", ts, {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true}, {"drives_on", true}, {"conf_mess", true}, {"pgno_valid", false}, {"ext_start", false}, {"pgno_bits", 0}})["payload"].value("pgno_req", false));
    ASSERT_TRUE(SendIpc(req, "STEP_AUT_EXT_PLC_IO", "plc4", ts, {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true}, {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", true}, {"ext_start", true}, {"pgno_bits", 3}, {"pgno_parity_bit", false}})["payload"].value("start_triggered", false));
    for (int i = 0; i < 2000; ++i) { const auto s = SendIpc(req, "GET_STATUS", "wc", ts)["payload"]; if (s.value("job_state", "") == "COMPLETED" && s.value("runner_state", "") == "IDLE") break; std::this_thread::sleep_for(std::chrono::milliseconds(8)); }
    EXPECT_EQ(SendIpc(req, "GET_STATUS", "wcf", ts)["payload"].value("job_state", ""), "COMPLETED");
    EXPECT_FALSE(SendIpc(req, "GET_WAVE7_CELL_SPLINE_STATE", "w7p", ts)["payload"].value("pro_act", true));
    { std::ofstream(base / "pins" / "estop_assert", std::ios::binary) << "1"; }
    for (int i = 0; i < 200; ++i) { if (SendIpc(req, "GET_STATUS", "es", ts)["payload"].value("runner_state", "") == "FAULT_LATCHED") break; std::this_thread::sleep_for(std::chrono::milliseconds(8)); }
    const auto sb = SendIpc(req, "EXPORT_SUPPORT_BUNDLE", "sb1", ts, {{"bundle_id", "diag_estop_01"}});
    ASSERT_EQ(sb.value("type", ""), "SUPPORT_BUNDLE_EXPORTED"); EXPECT_TRUE(sb["payload"].value("manifest_verified", false)); EXPECT_EQ(sb["payload"].value("manifest_sha256", "").size(), 64u);
    EXPECT_EQ(robotcontroller::planning::SupportBundleExporter::VerifyBundleManifest(std::filesystem::u8path(sb["payload"].value("bundle_dir", ""))), robotcontroller::planning::PayloadRegistryStatus::OK);
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
}
TEST(SplineCellIpcAndDebt01R3Test, PropertyLiveTwoDaemonCurvedGrooveMultiPassMidSeamBackwardOverlapRestartAndCrashIsolation) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b18u6_prop_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto sess_dir = base / "data" / "sessions" / "b18u6_prop", perc_dir = base / "data" / "sessions" / "perc_b18u6"; std::filesystem::create_directories(perc_dir);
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
        ASSERT_FALSE(perc_ep.empty()); std::cout << "[U6_LIVE_PERCEPTION] real_started=1 ep=" << perc_ep << "\n";
    }
    if (!perc_exe.empty()) ASSERT_TRUE(real_started);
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
                else if (tp == "ANALYZE_CURVED_GROOVE") {
                    const uint64_t now_ns = DefaultMonotonicNowNs(), srev = ws.value("scene_revision", 1ULL); std::array<double, 16> tbw = MakeSe3Rpy(-980, 0, 960, 0, 0, 0);
                    for (const auto& f : ws["frames"]) if (f.value("frame_id", "") == pl.value("workpiece_frame_id", "")) tbw = f["transform_parent_to_frame"].get<std::array<double, 16>>();
                    std::vector<std::array<double, 3>> kw, kb;
                    for (int i = 0; i < 6; ++i) { const double a = -0.30 + 0.12 * i; std::array<double, 3> p{80.0 * (std::cos(a) - 1.0), 80.0 * std::sin(a), 18.0 + 3.0 * std::sin(2.0 * a)}; kw.push_back(p); kb.push_back({tbw[0] * p[0] + tbw[1] * p[1] + tbw[2] * p[2] + tbw[3], tbw[4] * p[0] + tbw[5] * p[1] + tbw[6] * p[2] + tbw[7], tbw[8] * p[0] + tbw[9] * p[1] + tbw[10] * p[2] + tbw[11]}); }
                    const std::string pid = "cgp_" + std::to_string(++seq);
                    { std::ofstream(perc_dir / "ai_predictions.jsonl", std::ios::binary | std::ios::app) << nlohmann::json{{"ts_ns", now_ns}, {"model", "curved_groove_multipass_v1"}, {"proposal_id", pid}}.dump() << "\n"; }
                    nlohmann::json passes = nlohmann::json::array({{{"pass_index", 0}, {"pass_id", "p1"}, {"role", "ROOT"}, {"review_status", "proposal"}, {"delta_y_mm", 0.0}, {"delta_z_mm", 0.0}, {"weave_amplitude_mm", 0.8}, {"travel_speed_trim_ratio", 0.0}, {"wire_feed_trim_ratio", 0.0}, {"trim_clamped", false}}, {{"pass_index", 1}, {"pass_id", "p2"}, {"role", "CAP"}, {"review_status", "proposal"}, {"delta_y_mm", 0.0}, {"delta_z_mm", 2.5}, {"weave_amplitude_mm", 1.8}, {"travel_speed_trim_ratio", -0.08}, {"wire_feed_trim_ratio", 0.06}, {"trim_clamped", false}}});
                    mock_rep.send(zmq::buffer(nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "CURVED_GROOVE_PROPOSAL"}, {"correlation_id", cid}, {"ts_ms", 1}, {"payload", {{"ok", true}, {"world_snapshot", ws}, {"curved_groove_proposal", {{"proposal_id", pid}, {"seam_id", pl.value("seam_id", "g1")}, {"workpiece_frame_id", pl.value("workpiece_frame_id", "")}, {"review_status", "proposal"}, {"model_id", "curved_groove_multipass_v1"}, {"model_version", "0.1.0"}, {"ts_ns", now_ns}, {"scene_revision", srev}, {"T_base_workpiece", tbw}, {"total_arc_length_mm", 48.5}, {"max_root_gap_mm", 1.8}, {"confidence", 0.94}, {"spline_knots_wp_mm", kw}, {"spline_knots_base_mm", kb}, {"passes", passes}}}}}}.dump()), zmq::send_flags::none);
                }
            }
        });
    }
    ControllerDaemonHost host(MakeCfg(base, "b18u6_prop", perc_ep, 1u)); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    robotcore::kinematics::PositionerConfigPod pcfg{}; nlohmann::json tcp_4p, ext_4p;
    Make4PinSamples(base / "pkgs" / "ma2010_d500_8axis.yaml", {-975.0, 20.0, 845.0}, {0.0, -0.02, 0.04}, pcfg, tcp_4p, ext_4p);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 6000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1; HomeModel(req, "ma2010_d500_8axis", ts);
    ASSERT_EQ(SendIpc(req, "CALIBRATE_EXTERNAL_ROOT_4PIN", "c4", ts, {{"tcp_samples_base_mm", tcp_4p}, {"ext_samples_rad", ext_4p}}).value("type", ""), "EXTERNAL_ROOT_4PIN_CALIBRATED");
    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "rc", ts, {{"recipe_id", "mig_mp"}, {"wire_feed_mm_min", 6200.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 55.0}, {"preflow_ms", 2.0}, {"postflow_ms", 120.0}}).value("type", ""), "WELD_RECIPE_ACK");
    robotcore::kinematics::PositionerFkResultPod fk0{}; ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(pcfg, 0.0, 0.0, fk0, true), robotcore::kinematics::PositionerStatus::OK);
    const auto t_bw = MulSe3(fk0.world_to_faceplate, MakeSe3Rpy(-20.0, 0.0, 0.0, 0.0, 0.0, 0.0));
    const std::vector<std::array<double, 3>> cad4{{0, 0, 0}, {80, 0, 0}, {0, 60, 0}, {20, 20, 30}}; std::vector<std::array<double, 3>> tcp4;
    for (const auto& c : cad4) tcp4.push_back({t_bw[0] * c[0] + t_bw[1] * c[1] + t_bw[2] * c[2] + t_bw[3], t_bw[4] * c[0] + t_bw[5] * c[1] + t_bw[6] * c[2] + t_bw[7], t_bw[8] * c[0] + t_bw[9] * c[1] + t_bw[10] * c[2] + t_bw[11]});
    ASSERT_EQ(SendIpc(req, "CALIBRATE_BASE_INDIRECT_4PT", "cb4", ts, {{"frame_id", "wp_pipe"}, {"cad_points_wp_mm", cad4}, {"tcp_points_base_mm", tcp4}}).value("type", ""), "BASE_INDIRECT_CALIBRATED");
    ASSERT_EQ(SendIpc(req, "CONFIGURE_AUT_EXT_CELL", "aep", ts, {{"user_saf_closed", true}, {"aut_ext_enabled", true}, {"move_enable_input_index", 101}, {"pgno_type", "BINARY"}, {"pgno_length", 8}, {"pgno_parity", "EVEN"}, {"allowlist", nlohmann::json::array({{{"pgno", 1}, {"job_id", "sp_mp_01"}}})}}).value("type", ""), "AUT_EXT_CELL_CONFIGURED");
    const nlohmann::json gr_args{{"workpiece_frame_id", "wp_pipe"}, {"seam_id", "pipe_g1"}, {"groove_preset", "curved_pipe_v_groove"}, {"station_count", 6}, {"radius_mm", 90.0}, {"sweep_deg", 32.0}, {"base_depth_mm", 5.5}, {"nominal_bead_area_mm2", 16.0}};
    const auto g1 = SendIpc(req, "ANALYZE_CURVED_WELD_GROOVE", "ag1", ts, gr_args); ASSERT_EQ(g1.value("type", ""), "CURVED_GROOVE_PROPOSAL_READY") << g1.dump();
    EXPECT_EQ(SendIpc(req, "START_JOB", "blk_s", ts, {{"allow_t1_dry_run", true}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_EQ(SendIpc(req, "PLAN_SPLINE_MULTIPASS_WELD_JOB", "blk_p", ts, {{"job_id", "sp_blk"}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "au0", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    (void)SendIpc(req, "STEP_AUT_EXT_PLC_IO", "p0", ts, {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true}, {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false}, {"ext_start", false}, {"pgno_bits", 0}});
    ASSERT_TRUE(SendIpc(req, "STEP_AUT_EXT_PLC_IO", "p1", ts, {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true}, {"drives_on", true}, {"conf_mess", true}, {"pgno_valid", false}, {"ext_start", false}, {"pgno_bits", 0}})["payload"].value("pgno_req", false));
    EXPECT_EQ(SendIpc(req, "STEP_AUT_EXT_PLC_IO", "p2", ts, {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true}, {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", true}, {"ext_start", true}, {"pgno_bits", 1}, {"pgno_parity_bit", true}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_FALSE(SendIpc(req, "GET_WAVE7_CELL_SPLINE_STATE", "w7na", ts)["payload"].value("pro_act", true));
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "t10", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "CONFIGURE_AUT_EXT_CELL", "aedis", ts, {{"aut_ext_enabled", false}}).value("type", ""), "AUT_EXT_CELL_CONFIGURED");
    ASSERT_EQ(SendIpc(req, "REVIEW_CURVED_GROOVE_PROPOSAL", "rj", ts, {{"proposal_id", g1["payload"].value("proposal_id", "")}, {"decision", "reject"}}).value("type", ""), "CURVED_GROOVE_PROPOSAL_REVIEWED");
    const auto g2 = SendIpc(req, "ANALYZE_CURVED_WELD_GROOVE", "ag2", ts, gr_args); ASSERT_EQ(g2.value("type", ""), "CURVED_GROOVE_PROPOSAL_READY");
    ASSERT_EQ(SendIpc(req, "REVIEW_CURVED_GROOVE_PROPOSAL", "ac", ts, {{"proposal_id", g2["payload"].value("proposal_id", "")}, {"decision", "accept"}}).value("type", ""), "CURVED_GROOVE_PROPOSAL_REVIEWED");
    const auto sp = SendIpc(req, "PLAN_SPLINE_MULTIPASS_WELD_JOB", "psp", ts, {{"job_id", "sp_mp_01"}, {"travel_speed_mm_s", 55.0}, {"min_interpass_bridge_steps", 160}});
    ASSERT_EQ(sp.value("type", ""), "SPLINE_MULTIPASS_WELD_JOB_PLANNED"); EXPECT_GE(sp["payload"].value("window_count", 0u), 2u);
    EXPECT_FALSE(SendIpc(req, "GET_MULTISEAM_CAD_ZONE_STATE", "msz", ts)["payload"].value("multiseam_armed", true));
    EXPECT_TRUE(SendIpc(req, "GET_WAVE7_CELL_SPLINE_STATE", "w7s", ts)["payload"].value("spline_multipass_armed", false));
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "au", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "START_JOB", "st1", ts, {{"allow_t1_dry_run", false}}).value("type", ""), "JOB_STARTED");
    bool arc_seen = false;
    for (int i = 0; i < 800; ++i) { if (SendIpc(req, "GET_WELD_STATE", "wa", ts)["payload"].value("arc_on", false)) { arc_seen = true; break; } std::this_thread::sleep_for(std::chrono::milliseconds(6)); }
    ASSERT_TRUE(arc_seen);
    for (int i = 0; i < 12; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(8));
        const auto st = SendIpc(req, "GET_STATUS", "spw", ts)["payload"];
        if (st.value("current_segment", 0u) != 1u || !SendIpc(req, "GET_WELD_STATE", "waw", ts)["payload"].value("arc_on", false)) break;
    }
    ASSERT_EQ(SendIpc(req, "PAUSE_JOB", "pz", ts, {}).value("type", ""), "JOB_PAUSED");
    bool pause_settled = false;
    for (int i = 0; i < 200; ++i) {
        const auto jp = SendIpc(req, "GET_JOINT_POSITIONS", "jpz", ts)["payload"];
        double max_qd = 1.0;
        if (jp.contains("qd11") && jp["qd11"].is_array() && !jp["qd11"].empty()) {
            max_qd = 0.0;
            for (const auto& v : jp["qd11"]) { if (!v.is_number()) { max_qd = 1.0; break; } max_qd = std::max(max_qd, std::fabs(v.get<double>())); }
        }
        if (max_qd <= 1.0e-6) { pause_settled = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(6));
    }
    ASSERT_TRUE(pause_settled);
    ASSERT_EQ(SendIpc(req, "STOP_JOB", "stp", ts, {}).value("type", ""), "JOB_STOPPED"); WaitIdle(req, ts);
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "t1", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    EXPECT_EQ(SendIpc(req, "STEP_BACKWARD_ON_PATH", "bw_noack", ts, {{"retrace_distance_mm", 12.0}, {"t1_retrace_speed_mm_s", 45.0}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    ASSERT_EQ(SendIpc(req, "ACK_BACKWARD_WARNING", "ack", ts, {{"operator_confirmed", true}}).value("type", ""), "BACKWARD_WARNING_ACKED");
    ASSERT_EQ(SendIpc(req, "STEP_BACKWARD_ON_PATH", "bw", ts, {{"retrace_distance_mm", 12.0}, {"t1_retrace_speed_mm_s", 45.0}}).value("type", ""), "BACKWARD_ON_PATH_STARTED"); WaitIdle(req, ts);
    EXPECT_FALSE(SendIpc(req, "GET_WAVE7_CELL_SPLINE_STATE", "w7b", ts)["payload"].value("backward_warning_acked", true));
    ASSERT_EQ(SendIpc(req, "PREPARE_SEAM_OVERLAP_RESTART", "ov", ts, {}).value("type", ""), "SEAM_OVERLAP_RESTART_PREPARED");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "au2", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "START_JOB", "st2", ts, {{"allow_t1_dry_run", false}}).value("type", ""), "JOB_STARTED");
    for (int i = 0; i < 3000; ++i) { const auto s = SendIpc(req, "GET_STATUS", "wf", ts)["payload"]; if (s.value("job_state", "") == "COMPLETED" && s.value("runner_state", "") == "IDLE") break; std::this_thread::sleep_for(std::chrono::milliseconds(8)); }
    EXPECT_EQ(SendIpc(req, "GET_STATUS", "wff", ts)["payload"].value("job_state", ""), "COMPLETED");
    pguard.Kill(); const auto tk0 = std::chrono::steady_clock::now();
    EXPECT_EQ(SendIpc(req, "ANALYZE_CURVED_WELD_GROOVE", "dead", ts, gr_args)["payload"].value("error_code", ""), "IO_ERROR");
    EXPECT_LT((std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tk0).count()), 500.0);
    EXPECT_EQ(SendIpc(req, "GET_IO_STATE", "iof", ts)["payload"].value("safety_verdict", -1), 0);
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
    std::vector<JointStateRecord> d1; ASSERT_EQ(JointStateLogger::ReadRecordsJsonl(sess_dir / "joint_states.jsonl", d1), LogStatus::OK); ASSERT_FALSE(d1.empty());
    uint64_t max_skew_ns = 0, d9_cnt = 0;
    for (const auto& lp : {sess_dir / "weld_process.jsonl", sess_dir / "safety_events.jsonl", sess_dir / "operator_events.jsonl", sess_dir / "ui_events.jsonl", perc_dir / "ai_predictions.jsonl"}) {
        std::ifstream in(lp, std::ios::binary); if (!in.is_open()) continue;
        for (std::string ln; std::getline(in, ln);) { if (ln.empty()) continue; const auto j = nlohmann::json::parse(ln, nullptr, false); ASSERT_TRUE(j.is_object()); max_skew_ns = std::max(max_skew_ns, NearestSkewNs(d1, j.value("ts_ns", 0ULL))); d9_cnt += (lp.filename() == "ai_predictions.jsonl"); }
    }
    EXPECT_LT(max_skew_ns, 1000000ULL); EXPECT_GT(d9_cnt, 0ULL);
}
TEST(SplineCellIpcAndDebt01R3Test, FuzzFiveHundredAdversarialWave7PayloadsAndCorruptRegistriesFailClosed) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b18u6_fuzz_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ControllerDaemonHost host(MakeCfg(base, "b18u6_fuzz")); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 4000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1; HomeModel(req, "ma2010_analytical", ts);
    static constexpr const char* kCmds[] = {"CONFIGURE_TOOL_PAYLOAD", "CONFIGURE_AUT_EXT_CELL", "STEP_AUT_EXT_PLC_IO", "ANALYZE_CURVED_WELD_GROOVE", "REVIEW_CURVED_GROOVE_PROPOSAL", "PLAN_SPLINE_MULTIPASS_WELD_JOB", "ACK_BACKWARD_WARNING", "STEP_BACKWARD_ON_PATH", "PREPARE_SEAM_OVERLAP_RESTART", "EXPORT_SUPPORT_BUNDLE", "IMPORT_WELD_JOB"};
    std::mt19937_64 rng(20261128ULL);
    for (int i = 0; i < 500; ++i) {
        const uint64_t r = rng(); const char* cmd = kCmds[r % 11u];
        nlohmann::json pl = {{"job_id", (r & 1u) ? "../bad" : "CON"}, {"bundle_id", "../escape"}, {"pgno_length", 0}, {"mass_kg", (r & 2u) ? -5.0 : 999.0}, {"retrace_distance_mm", (r & 4u) ? 0.5 : 999.0}, {"t1_retrace_speed_mm_s", 400.0}, {"proposal_id", "bad/id"}, {"operator_confirmed", false}};
        const auto frep = SendIpc(req, cmd, "fz" + std::to_string(i), ts, std::move(pl));
        ASSERT_TRUE(frep.is_object()); EXPECT_EQ(frep.value("type", ""), "ERROR"); EXPECT_NE(frep["payload"].value("error_code", ""), "UNSUPPORTED_COMMAND");
    }
    EXPECT_EQ(SendIpc(req, "GET_IO_STATE", "io", ts)["payload"].value("safety_verdict", -1), 0);
    const auto zdir = base / "jobs" / "tools" / "zones" / "ma2010_analytical", pdir = base / "jobs" / "tools" / "payloads" / "ma2010_analytical";
    std::filesystem::create_directories(zdir); std::filesystem::create_directories(pdir);
    { std::ofstream(zdir / "zones_rev_000001.json", std::ios::binary) << "{corrupt"; }
    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "rez", ts, {{"model_id", "ma2010_analytical"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    EXPECT_EQ(SendIpc(req, "START_HOMING", "hmz", ts, {{"speed_scale", 0.25}})["payload"].value("error_code", ""), "IO_ERROR");
    EXPECT_EQ(SendIpc(req, "STEP_BACKWARD_ON_PATH", "bzc", ts, {})["payload"].value("error_code", ""), "IO_ERROR");
    { std::ofstream(pdir / "payload_rev_000001.json", std::ios::binary) << "{corrupt"; }
    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "re", ts, {{"model_id", "ma2010_analytical"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    EXPECT_EQ(SendIpc(req, "JOG_JOINT", "jc", ts, {{"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.15}})["payload"].value("error_code", ""), "IO_ERROR");
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
}
TEST(SplineCellIpcAndDebt01R3Test, TimingWave7StateQueryAndAutExtStepLatencyWithinBudget) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b18u6_time_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ControllerDaemonHost host(MakeCfg(base, "b18u6_time")); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 4000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1; HomeModel(req, "ma2010_analytical", ts);
    std::vector<double> samples_ms; samples_ms.reserve(200);
    for (int i = 0; i < 200; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        const auto rep = (i & 1) ? SendIpc(req, "STEP_AUT_EXT_PLC_IO", "tm", ts, {{"move_enable", false}, {"drives_off_n", true}, {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false}, {"ext_start", false}, {"pgno_bits", 0}})
                                 : SendIpc(req, "GET_WAVE7_CELL_SPLINE_STATE", "tm", ts);
        samples_ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        ASSERT_NE(rep.value("type", ""), "ERROR");
    }
    std::sort(samples_ms.begin(), samples_ms.end());
    EXPECT_LT(samples_ms[100], 5.0); EXPECT_LT(samples_ms[198], 25.0);
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
}
