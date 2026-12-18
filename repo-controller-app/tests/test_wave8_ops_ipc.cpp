#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/rt/RtPlatformQualification.hpp>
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
void WriteFixtures(const std::filesystem::path& dir) {
    std::filesystem::create_directories(dir);
    std::filesystem::copy_file(std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml", dir / "ma2010_analytical.yaml", std::filesystem::copy_options::overwrite_existing);
    std::ofstream(dir / "ma2010_weld6.yaml", std::ios::binary | std::ios::trunc)
        << "name: ma2010_weld6\nkinematics: {convention: standard_dh, ik_solver: auto, wrist_type: spherical, tcp_xyz_mm: [0, 0, 100], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: ["
        << "{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}},"
        << "{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},"
        << "{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},"
        << "{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},"
        << "{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},"
        << "{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\n"
        << "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -3000, workspace_x_max: 3000, workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
}
ControllerDaemonConfig MakeCfg(const std::filesystem::path& base, const std::string& sid, const std::string& perc_ep = "", uint32_t stride = 5u) {
    WriteFixtures(base / "pkgs"); std::filesystem::create_directories(base / "jobs"); std::filesystem::create_directories(base / "pins");
    ControllerDaemonConfig c{}; c.rep_endpoint = c.pub_endpoint = "tcp://127.0.0.1:0"; c.perception_rep_endpoint = perc_ep; c.perception_timeout_ms = 220;
    c.packages_dir = base / "pkgs"; c.jobs_dir = base / "jobs"; c.data_root = base / "data"; c.sim_pin_dir = base / "pins"; c.session_id = sid; c.cycle_sleep_us = 300; c.d1_decimation_stride = stride; c.disk_probe_fn = &HealthyDisk; return c;
}
void HomeModel(zmq::socket_t& req, const char* mid, int64_t& ts) {
    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "sel", ts, {{"model_id", mid}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(SendIpc(req, "START_HOMING", "hm", ts, {{"speed_scale", 0.25}}).value("type", ""), "HOMING_STATE");
    for (int i = 0; i < 1500; ++i) { const auto s = SendIpc(req, "GET_STATUS", "hs", ts)["payload"]; if (s.value("is_homed", false) && s.value("runner_state", "") == "IDLE") return; std::this_thread::sleep_for(std::chrono::milliseconds(8)); }
    FAIL() << "Homing timed out";
}
void WaitIdle(zmq::socket_t& req, int64_t& ts) {
    for (int i = 0; i < 1500; ++i) { if (SendIpc(req, "GET_STATUS", "wi", ts)["payload"].value("runner_state", "") == "IDLE" && SendIpc(req, "GET_WELD_STATE", "ww", ts)["payload"].value("weld_state", "IDLE") == "IDLE") return; std::this_thread::sleep_for(std::chrono::milliseconds(8)); }
    FAIL() << "Motion idle timeout";
}
uint64_t NearestSkewNs(const std::vector<JointStateRecord>& d1, uint64_t ts) { auto it = std::lower_bound(d1.begin(), d1.end(), ts, [](const JointStateRecord& r, uint64_t t) { return r.ts_ns < t; }); uint64_t b = UINT64_MAX; if (it != d1.end()) b = std::min(b, it->ts_ns - ts); if (it != d1.begin()) b = std::min(b, ts - std::prev(it)->ts_ns); return b; }
std::string EnvStr(const char* n) {
#ifdef _WIN32
    char* v = nullptr; std::size_t l = 0; if (_dupenv_s(&v, &l, n) == 0 && v != nullptr) { std::string s(v); std::free(v); return s; } return {};
#else
    const char* v = std::getenv(n); return v ? std::string(v) : std::string{};
#endif
}
}  // namespace
TEST(Wave8OpsDaemonIpcR3Test, UnitLogbookSubmitCia402RtQualificationAndMachineTendE7SkillGates) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b19u6_unit_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ControllerDaemonHost host(MakeCfg(base, "b19u6_unit")); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 5000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1; HomeModel(req, "ma2010_weld6", ts);
    const auto rtq = SendIpc(req, "GET_RT_QUALIFICATION_SNAPSHOT", "rtq0", ts);
    ASSERT_EQ(rtq.value("type", ""), "RT_QUALIFICATION_SNAPSHOT") << rtq.dump();
    EXPECT_FALSE(rtq["payload"].value("hard_rt_qualified", true)); EXPECT_FALSE(rtq["payload"].value("preempt_rt_detected", true));
    EXPECT_NE(rtq["payload"].value("failure_mask", 0u) & robotcore::rt::RT_QUAL_FAIL_NOT_PREEMPT_RT, 0u);
    ASSERT_EQ(SendIpc(req, "CONFIGURE_LOGBOOK_FILTER", "lbf", ts, {{"enabled_mask", 0x3FFFFu}, {"append_entry", {{"type", "NOTIFICATION"}, {"user_class", "EXPERT"}, {"code", "KSS01001"}, {"module_name", "CELL"}, {"message", "Wave8 commissioned"}}}}).value("type", ""), "LOGBOOK_FILTER_CONFIGURED");
    const auto lbq = SendIpc(req, "QUERY_LOGBOOK", "lbq", ts, {{"max_results", 16}});
    ASSERT_EQ(lbq.value("type", ""), "LOGBOOK_ENTRIES"); EXPECT_GE(lbq["payload"]["entries"].size(), 1u);

    EXPECT_EQ(SendIpc(req, "CONFIGURE_SUBMIT_TASK", "sbad", ts, {{"rules", nlohmann::json::array({{{"rule_id", "r_bad"}, {"raw_statement", "PTP {A1 10}"}, {"op", "COPY_IN"}, {"in_a", 1}, {"in_b", 1}, {"target_out_pin", 2}}})}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    const auto rules_ok = nlohmann::json::array({{{"rule_id", "r_lamp"}, {"raw_statement", "$OUT[2] = $IN[1]"}, {"op", "COPY_IN"}, {"in_a", 1}, {"in_b", 1}, {"target_out_pin", 2}}, {{"rule_id", "r_stop"}, {"raw_statement", "ROB_STOP = $IN[3]"}, {"op", "REQUEST_ROB_STOP"}, {"in_a", 3}, {"in_b", 3}, {"stop_mode", "PATH_MAINTAINING"}}});
    EXPECT_EQ(SendIpc(req, "CONFIGURE_SUBMIT_TASK", "sconf", ts, {{"rules", rules_ok}, {"robot_job_out_mask64", 2ULL}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    const auto w8c = SendIpc(req, "GET_WAVE8_CELL_OPS_STATE", "w8c", ts)["payload"];
    EXPECT_TRUE(w8c.value("submit_has_conflict", false)); EXPECT_EQ(w8c.value("submit_conflict_mask64", 0ULL), 2ULL);
    EXPECT_EQ(SendIpc(req, "CONTROL_SUBMIT_STATE", "sst_blk", ts, {{"action", "start"}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_EQ(SendIpc(req, "JOG_JOINT", "jc_blk", ts, {{"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.15}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_a0", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    EXPECT_EQ(SendIpc(req, "CONTROL_SUBMIT_STATE", "sdes_auto", ts, {{"action", "deselect"}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_t0", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "CONTROL_SUBMIT_STATE", "sdes_t1", ts, {{"action", "deselect"}}).value("type", ""), "SUBMIT_STATE_UPDATED");
    ASSERT_EQ(SendIpc(req, "CONFIGURE_SUBMIT_TASK", "sok", ts, {{"rules", rules_ok}}).value("type", ""), "SUBMIT_TASK_CONFIGURED");
    ASSERT_EQ(SendIpc(req, "CONTROL_SUBMIT_STATE", "sst", ts, {{"action", "start"}}).value("type", ""), "SUBMIT_STATE_UPDATED");
    ASSERT_EQ(SendIpc(req, "CONTROL_SUBMIT_STATE", "ssp1", ts, {{"action", "step"}, {"digital_in_mask64", 0x05ULL}}).value("type", ""), "SUBMIT_STATE_UPDATED");
    EXPECT_TRUE(SendIpc(req, "GET_WAVE8_CELL_OPS_STATE", "w8s1", ts)["payload"].value("rob_stop_latched", false));
    EXPECT_EQ(SendIpc(req, "JOG_JOINT", "j_blk", ts, {{"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.15}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    ASSERT_EQ(SendIpc(req, "CONTROL_SUBMIT_STATE", "ssp2", ts, {{"action", "step"}, {"digital_in_mask64", 0x01ULL}}).value("type", ""), "SUBMIT_STATE_UPDATED");
    EXPECT_FALSE(SendIpc(req, "GET_WAVE8_CELL_OPS_STATE", "w8s2", ts)["payload"].value("rob_stop_latched", true));

    const auto d0 = SendIpc(req, "STEP_CIA402_DRIVE_STATE", "d0", ts, {{"controlword_0x6040", 0x000Fu}, {"arm_supervision", true}});
    ASSERT_EQ(d0.value("type", ""), "CIA402_DRIVE_STEPPED"); EXPECT_FALSE(d0["payload"].value("operation_enabled", true));
    EXPECT_EQ(SendIpc(req, "STEP_CIA402_DRIVE_STATE", "d_flt_dis", ts, {{"controlword_0x6040", 0u}, {"arm_supervision", false}, {"sim_hw_fault_pin", true}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    EXPECT_EQ(SendIpc(req, "JOG_JOINT", "jd_blk", ts, {{"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.15}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    ASSERT_EQ(SendIpc(req, "STEP_CIA402_DRIVE_STATE", "d1", ts, {{"controlword_0x6040", 0x0006u}, {"arm_supervision", true}}).value("type", ""), "CIA402_DRIVE_STEPPED");
    ASSERT_EQ(SendIpc(req, "STEP_CIA402_DRIVE_STATE", "d2", ts, {{"controlword_0x6040", 0x0007u}, {"arm_supervision", true}}).value("type", ""), "CIA402_DRIVE_STEPPED");
    ASSERT_TRUE(SendIpc(req, "STEP_CIA402_DRIVE_STATE", "d3", ts, {{"controlword_0x6040", 0x000Fu}, {"arm_supervision", true}})["payload"].value("operation_enabled", false));

    const auto jp = SendIpc(req, "GET_JOINT_POSITIONS", "jp0", ts)["payload"]["q_rad"].get<std::vector<double>>();
    std::array<double, 11> q0{}, q1{}, q2{}; for (std::size_t i = 0; i < 6u; ++i) q0[i] = q1[i] = q2[i] = jp[i]; q1[0] += 0.08;
    EXPECT_EQ(SendIpc(req, "EXECUTE_TYPED_SKILL", "sk_clash", ts, {{"skill_id", "tend_clash"}, {"skill_kind", "MACHINE_TEND_PICK_PLACE"}, {"digital_out_mask64", 2ULL}, {"q_knots_rad", {q0, q1, q2}}, {"speed_scale", 0.45}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    const auto sk_ok = SendIpc(req, "EXECUTE_TYPED_SKILL", "sk_ok", ts, {{"skill_id", "tend_e7"}, {"skill_kind", "MACHINE_TEND_PICK_PLACE"}, {"digital_out_mask64", 16ULL}, {"q_knots_rad", {q0, q1, q2}}, {"speed_scale", 0.45}});
    ASSERT_EQ(sk_ok.value("type", ""), "TYPED_SKILL_EXECUTED") << sk_ok.dump();
    EXPECT_FALSE(sk_ok["payload"].value("arc_enabled", true)); WaitIdle(req, ts);
    EXPECT_EQ(SendIpc(req, "GET_WAVE8_CELL_OPS_STATE", "w8_done", ts)["payload"].value("skill_lifecycle_state", ""), "COMPLETED");
    ASSERT_EQ(SendIpc(req, "EXECUTE_TYPED_SKILL", "sk_pre", ts, {{"skill_id", "tend_pre"}, {"skill_kind", "MACHINE_TEND_PICK_PLACE"}, {"auto_start", false}, {"q_knots_rad", {q0, q1, q2}}})["payload"].value("lifecycle_state", ""), "PREFLIGHTED");
    ASSERT_EQ(SendIpc(req, "STOP_JOB", "st_can", ts).value("type", ""), "JOB_STOPPED");
    EXPECT_EQ(SendIpc(req, "GET_WAVE8_CELL_OPS_STATE", "w8_can", ts)["payload"].value("skill_lifecycle_state", ""), "CANCELLED");
    const auto hp = SendIpc(req, "GET_JOINT_POSITIONS", "hp0", ts)["payload"]["tcp_xyz_mm"].get<std::vector<double>>();
    const std::vector<std::array<double, 3>> lk{{hp[0] - 15.0, hp[1] - 20.0, hp[2] - 50.0}, {hp[0] - 15.0, hp[1] - 6.0, hp[2] - 50.0}, {hp[0] - 15.0, hp[1] + 6.0, hp[2] - 50.0}, {hp[0] - 15.0, hp[1] + 20.0, hp[2] - 50.0}};
    ASSERT_EQ(SendIpc(req, "EXECUTE_TYPED_SKILL", "sk_ls", ts, {{"skill_id", "laser_01"}, {"skill_kind", "POSTWELD_LASER_INSPECT_SWEEP"}, {"inspect_knots_mm", lk}, {"inspect_normal", {0.0, 0.0, 1.0}}, {"inspect_standoff_mm", 35.0}}).value("type", ""), "TYPED_SKILL_EXECUTED");
    WaitIdle(req, ts); ASSERT_EQ(host.Stop(), DaemonStatus::OK);
}

TEST(Wave8OpsDaemonIpcR3Test, PropertyLiveTwoDaemonBeadQaReworkGateCrashIsolationAndSubMsSync) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b19u6_prop_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto sess_dir = base / "data" / "sessions" / "b19u6_prop", perc_dir = base / "data" / "sessions" / "perc_b19u6"; std::filesystem::create_directories(perc_dir);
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
                else if (tp == "INSPECT_WELD_BEAD") {
                    const uint64_t now_ns = DefaultMonotonicNowNs(), srev = ws.value("scene_revision", 1ULL); std::array<double, 16> tbw{1, 0, 0, 750, 0, 1, 0, 0, 0, 0, 1, 450, 0, 0, 0, 1};
                    for (const auto& f : ws["frames"]) if (f.value("frame_id", "") == pl.value("workpiece_frame_id", "")) tbw = f["transform_parent_to_frame"].get<std::array<double, 16>>();
                    const std::string preset = pl.value("bead_preset", "iso5817_pass"), pid = "beadqa_" + std::to_string(++seq), qcls = (preset == "undercut_reject") ? "REJECT_DEFECT" : ((preset == "underfill_rework") ? "REWORK_CAP_PROPOSAL" : "PASS_QUALITY");
                    std::vector<std::array<double, 3>> kw, kb;
                    for (int i = 0; i < 5; ++i) { std::array<double, 3> p{8.0 * i, 0.0, 0.0}; kw.push_back(p); kb.push_back({tbw[0] * p[0] + tbw[1] * p[1] + tbw[2] * p[2] + tbw[3], tbw[4] * p[0] + tbw[5] * p[1] + tbw[6] * p[2] + tbw[7], tbw[8] * p[0] + tbw[9] * p[1] + tbw[10] * p[2] + tbw[11]}); }
                    { std::ofstream(perc_dir / "ai_predictions.jsonl", std::ios::binary | std::ios::app) << nlohmann::json{{"ts_ns", now_ns}, {"model", "postweld_bead_inspector_v1"}, {"proposal_id", pid}}.dump() << "\n"; }
                    mock_rep.send(zmq::buffer(nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "WELD_BEAD_INSPECTION"}, {"correlation_id", cid}, {"ts_ms", 1}, {"payload", {{"ok", true}, {"world_snapshot", ws}, {"weld_bead_inspection", {
                        {"proposal_id", pid}, {"seam_id", pl.value("seam_id", "s1")}, {"workpiece_frame_id", pl.value("workpiece_frame_id", "")}, {"review_status", "proposal"}, {"quality_class", qcls},
                        {"rework_permitted", qcls == "REWORK_CAP_PROPOSAL"}, {"trim_clamped", false}, {"defect_reason", qcls == "PASS_QUALITY" ? "NONE" : "DEFECT"},
                        {"model_id", "postweld_bead_inspector_v1"}, {"model_version", "0.1.0"}, {"ts_ns", now_ns}, {"scene_revision", srev}, {"T_base_workpiece", tbw},
                        {"total_arc_length_mm", 32.0}, {"rework_travel_trim_ratio", qcls == "REWORK_CAP_PROPOSAL" ? -0.12 : 0.0}, {"rework_wire_trim_ratio", qcls == "REWORK_CAP_PROPOSAL" ? 0.14 : 0.0},
                        {"confidence", 0.93}, {"spline_knots_wp_mm", kw}, {"spline_knots_base_mm", kb}, {"rework_knots_wp_mm", qcls == "REWORK_CAP_PROPOSAL" ? kw : std::vector<std::array<double, 3>>{}},
                        {"rework_knots_base_mm", qcls == "REWORK_CAP_PROPOSAL" ? kb : std::vector<std::array<double, 3>>{}}, {"stations", nlohmann::json::array({{{"surface_normal_wp", {0.0, 0.0, 1.0}}}})}}}}}}.dump()), zmq::send_flags::none);
                }
            }
        });
    }
    ControllerDaemonHost host(MakeCfg(base, "b19u6_prop", perc_ep, 1u)); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 6000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1; HomeModel(req, "ma2010_weld6", ts);
    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "rc", ts, {{"recipe_id", "mig_w8"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 175.0}, {"travel_speed_mm_s", 40.0}}).value("type", ""), "WELD_RECIPE_ACK");
    const auto hp = SendIpc(req, "GET_JOINT_POSITIONS", "hp", ts)["payload"]["tcp_xyz_mm"].get<std::vector<double>>();
    const std::vector<std::array<double, 3>> cad4{{0, 0, 0}, {60, 0, 0}, {0, 60, 0}, {20, 20, 25}}, tcp4{{hp[0] - 20.0, hp[1], hp[2] - 35.0}, {hp[0] + 40.0, hp[1], hp[2] - 35.0}, {hp[0] - 20.0, hp[1] + 60.0, hp[2] - 35.0}, {hp[0], hp[1] + 20.0, hp[2] - 10.0}};
    ASSERT_EQ(SendIpc(req, "CALIBRATE_BASE_INDIRECT_4PT", "cb", ts, {{"frame_id", "wp_bead"}, {"cad_points_wp_mm", cad4}, {"tcp_points_base_mm", tcp4}}).value("type", ""), "BASE_INDIRECT_CALIBRATED");

    const auto rej = SendIpc(req, "INSPECT_POSTWELD_BEAD", "ib1", ts, {{"workpiece_frame_id", "wp_bead"}, {"seam_id", "sm_w8"}, {"bead_preset", "undercut_reject"}, {"station_count", 5}, {"seam_length_mm", 32.0}});
    ASSERT_EQ(rej.value("type", ""), "POSTWELD_BEAD_INSPECTED") << rej.dump();
    EXPECT_TRUE(SendIpc(req, "GET_WAVE8_CELL_OPS_STATE", "w8r", ts)["payload"].value("bead_reject_latched", false));
    EXPECT_EQ(SendIpc(req, "JOG_JOINT", "j_rblk", ts, {{"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.15}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_EQ(SendIpc(req, "REVIEW_BEAD_INSPECTION", "rv_bad", ts, {{"proposal_id", rej["payload"].value("proposal_id", "")}, {"decision", "accept"}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_auto", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    EXPECT_EQ(SendIpc(req, "REVIEW_BEAD_INSPECTION", "rv_auto", ts, {{"proposal_id", rej["payload"].value("proposal_id", "")}, {"decision", "ack_defect"}, {"operator_confirmed", true}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    EXPECT_EQ(SendIpc(req, "INSPECT_POSTWELD_BEAD", "ib_bypass", ts, {{"workpiece_frame_id", "wp_bead"}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_TRUE(SendIpc(req, "GET_WAVE8_CELL_OPS_STATE", "w8r2", ts)["payload"].value("bead_reject_latched", false));
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_t1", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "REVIEW_BEAD_INSPECTION", "rv_ack", ts, {{"proposal_id", rej["payload"].value("proposal_id", "")}, {"decision", "ack_defect"}, {"operator_confirmed", true}}).value("type", ""), "BEAD_INSPECTION_REVIEWED");

    const auto rwp = SendIpc(req, "INSPECT_POSTWELD_BEAD", "ib2", ts, {{"workpiece_frame_id", "wp_bead"}, {"seam_id", "sm_w8"}, {"bead_preset", "underfill_rework"}, {"station_count", 5}, {"seam_length_mm", 32.0}});
    ASSERT_EQ(rwp.value("type", ""), "POSTWELD_BEAD_INSPECTED") << rwp.dump();
    EXPECT_EQ(SendIpc(req, "EXECUTE_TYPED_SKILL", "sk_unrev", ts, {{"skill_id", "rw_unrev"}, {"skill_kind", "APPROVED_CAP_REWORK_PASS"}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    ASSERT_EQ(SendIpc(req, "REVIEW_BEAD_INSPECTION", "rv_ok", ts, {{"proposal_id", rwp["payload"].value("proposal_id", "")}, {"decision", "accept"}}).value("type", ""), "BEAD_INSPECTION_REVIEWED");
    const auto rw_exec = SendIpc(req, "EXECUTE_TYPED_SKILL", "sk_rw", ts, {{"skill_id", "rw_01"}, {"skill_kind", "APPROVED_CAP_REWORK_PASS"}, {"auto_start", true}});
    ASSERT_EQ(rw_exec.value("type", ""), "TYPED_SKILL_EXECUTED") << rw_exec.dump();
    WaitIdle(req, ts);
    EXPECT_EQ(SendIpc(req, "EXECUTE_TYPED_SKILL", "sk_rw2", ts, {{"skill_id", "rw_02"}, {"skill_kind", "APPROVED_CAP_REWORK_PASS"}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");

    pguard.Kill(); const auto tk0 = std::chrono::steady_clock::now();
    EXPECT_EQ(SendIpc(req, "INSPECT_POSTWELD_BEAD", "ib_dead", ts, {{"workpiece_frame_id", "wp_bead"}, {"seam_id", "sm_w8"}})["payload"].value("error_code", ""), "IO_ERROR");
    const double dead_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tk0).count();
    EXPECT_LT(dead_ms, 500.0);
    EXPECT_EQ(SendIpc(req, "GET_IO_STATE", "io_ok", ts)["payload"].value("safety_verdict", -1), 0);
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);

    std::vector<JointStateRecord> d1; ASSERT_EQ(JointStateLogger::ReadRecordsJsonl(sess_dir / "joint_states.jsonl", d1), LogStatus::OK); ASSERT_FALSE(d1.empty());
    uint64_t max_skew_ns = 0, d9_cnt = 0;
    for (const auto& lp : {sess_dir / "weld_process.jsonl", sess_dir / "operator_events.jsonl", sess_dir / "ui_events.jsonl", sess_dir / "safety_events.jsonl", perc_dir / "ai_predictions.jsonl"}) {
        std::ifstream in(lp, std::ios::binary); if (!in.is_open()) continue;
        for (std::string ln; std::getline(in, ln);) { if (ln.empty()) continue; const auto j = nlohmann::json::parse(ln, nullptr, false); ASSERT_TRUE(j.is_object()); max_skew_ns = std::max(max_skew_ns, NearestSkewNs(d1, j.value("ts_ns", 0ULL))); d9_cnt += (lp.filename() == "ai_predictions.jsonl"); }
    }
    EXPECT_LT(max_skew_ns, 1000000ULL); EXPECT_GT(d9_cnt, 0ULL);
}

TEST(Wave8OpsDaemonIpcR3Test, FuzzFourHundredAdversarialWave8PayloadsAndCorruptLogbookFailClosed) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b19u6_fuzz_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ControllerDaemonHost host(MakeCfg(base, "b19u6_fuzz")); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 4000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1; HomeModel(req, "ma2010_analytical", ts);
    static constexpr const char* kCmds[] = {"QUERY_LOGBOOK", "CONFIGURE_LOGBOOK_FILTER", "CONFIGURE_SUBMIT_TASK", "CONTROL_SUBMIT_STATE", "STEP_CIA402_DRIVE_STATE", "INSPECT_POSTWELD_BEAD", "REVIEW_BEAD_INSPECTION", "EXECUTE_TYPED_SKILL", "GET_RT_QUALIFICATION_SNAPSHOT"};
    std::mt19937_64 rng(20261129ULL);
    for (int i = 0; i < 400; ++i) {
        const uint64_t r = rng(); const char* cmd = kCmds[r % 9u]; nlohmann::json frep;
        if (i % 10 == 0) frep = SendRaw(req, (r & 1u) ? "{bad_json" : nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", cmd}, {"correlation_id", "fz"}, {"ts_ms", -5}, {"payload", 42}}.dump());
        else {
            nlohmann::json pl;
            switch (r % 5u) {
            case 0: pl = {{"max_results", 0}, {"enabled_mask", 0x999999ULL}, {"action", "bogus"}, {"controlword_0x6040", 999999}, {"workpiece_frame_id", "base"}, {"proposal_id", "bad/id"}, {"decision", "bogus"}, {"skill_kind", "BOGUS"}, {"min_total_cycles", 0}}; break;
            case 1: pl = {{"max_results", "str"}, {"append_entry", {{"type", "ERROR_MSG"}, {"user_class", "USER"}, {"code", "C1"}, {"module_name", "M1"}, {"message", std::string(300, 'x')}}}, {"rules", "not_arr"}, {"action", 123}, {"controlword_0x6040", -7}, {"workpiece_frame_id", "wp"}, {"station_count", 4.5}, {"proposal_id", "p1"}, {"decision", "ack_defect"}, {"skill_kind", "MACHINE_TEND_PICK_PLACE"}, {"q_knots_rad", nlohmann::json::array()}, {"max_p99_jitter_ns", 0}}; break;
            case 2: pl = {{"filter_mask", -1}, {"rules", std::vector<nlohmann::json>(35, {{"rule_id", "r"}, {"raw_statement", "$OUT[1]=TRUE"}, {"op", "SET_CONST"}})}, {"action", "step"}, {"digital_in_mask64", "bad"}, {"controlword_0x6040", 1}, {"dc_bus_ready", "no"}, {"workpiece_frame_id", "../escape"}, {"seam_length_mm", 2.0}, {"proposal_id", "p1"}, {"decision", "accept"}, {"skill_kind", "POSTWELD_LASER_INSPECT_SWEEP"}, {"inspect_knots_mm", {{0, 0, 0}}}, {"min_total_cycles", "nan"}}; break;
            case 3: pl = {{"max_results", 999}, {"append_entry", {{"type", "STATUS"}, {"user_class", "USER"}, {"code", "C1"}, {"module_name", "M1"}, {"message", "bad\x01msg"}}}, {"rules", nlohmann::json::array({{{"rule_id", "r1"}, {"raw_statement", "$OUT[99]=TRUE"}, {"op", "SET_CONST"}, {"target_out_pin", 99}}})}, {"action", "step"}, {"digital_in_mask64", 1}, {"plc_stop_req", "BOGUS"}, {"controlword_0x6040", 70000}, {"workpiece_frame_id", "wp"}, {"spatter_outlier_ratio", 0.9}, {"proposal_id", ""}, {"decision", "reject"}, {"skill_kind", "MACHINE_TEND_PICK_PLACE"}, {"use_time_blocks", true}, {"q_knots_rad", {std::array<double, 11>{}, std::array<double, 11>{}}}, {"segment_time_block_s", nlohmann::json::array()}, {"min_total_cycles", -3}}; break;
            default: pl = nlohmann::json::object(); if (std::string(cmd) == "QUERY_LOGBOOK" || std::string(cmd) == "GET_RT_QUALIFICATION_SNAPSHOT") pl["max_results"] = 0, pl["min_total_cycles"] = 0; break;
            }
            frep = SendIpc(req, cmd, "fz" + std::to_string(i), ts, std::move(pl));
        }
        ASSERT_TRUE(frep.is_object()); EXPECT_EQ(frep.value("type", ""), "ERROR") << cmd << " iter=" << i << " rep=" << frep.dump();
        EXPECT_NE(frep["payload"].value("error_code", ""), "UNSUPPORTED_COMMAND");
    }
    const auto lb_dir = base / "jobs" / "tools" / "logbook" / "ma2010_analytical"; std::filesystem::create_directories(lb_dir);
    { std::ofstream(lb_dir / "logbook_v1.json", std::ios::binary) << "{corrupt"; }
    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "re", ts, {{"model_id", "ma2010_analytical"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    EXPECT_EQ(SendIpc(req, "QUERY_LOGBOOK", "qlc", ts)["payload"].value("error_code", ""), "IO_ERROR");
    EXPECT_EQ(SendIpc(req, "JOG_JOINT", "jlc", ts, {{"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.15}})["payload"].value("error_code", ""), "IO_ERROR");
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
}

TEST(Wave8OpsDaemonIpcR3Test, TimingWave8StateAndRtQualificationQueryWithinBudget) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("b19u6_time_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ControllerDaemonHost host(MakeCfg(base, "b19u6_time")); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 4000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1; HomeModel(req, "ma2010_analytical", ts);
    std::vector<double> samples_ms; samples_ms.reserve(200);
    for (int i = 0; i < 200; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        const auto rep = (i & 1) ? SendIpc(req, "GET_RT_QUALIFICATION_SNAPSHOT", "tm", ts) : SendIpc(req, "GET_WAVE8_CELL_OPS_STATE", "tm", ts);
        samples_ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        ASSERT_NE(rep.value("type", ""), "ERROR");
    }
    std::sort(samples_ms.begin(), samples_ms.end()); EXPECT_LT(samples_ms[100], 5.0); EXPECT_LT(samples_ms[198], 25.0);
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
}
