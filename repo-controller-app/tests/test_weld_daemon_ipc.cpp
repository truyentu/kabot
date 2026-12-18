#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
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
using namespace robotcontroller::welding;

std::atomic<uint64_t> g_u5_seq{1ULL};
std::filesystem::path MakeScratch(const char* tag) {
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("e4u5_" + std::string(tag) + "_" + std::to_string(DefaultMonotonicNowNs()) + "_" + std::to_string(g_u5_seq.fetch_add(1ULL)));
}
std::string MakeReq(const std::string& type, const std::string& cid, int64_t ts_ms, const nlohmann::json& payload = nlohmann::json::object()) {
    return nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type}, {"correlation_id", cid}, {"ts_ms", ts_ms}, {"payload", payload}}.dump();
}
nlohmann::json SendReq(zmq::socket_t& req, const std::string& raw) {
    req.send(zmq::buffer(raw), zmq::send_flags::none); zmq::message_t rep; const auto res = req.recv(rep, zmq::recv_flags::none);
    EXPECT_TRUE(res.has_value()); return res.has_value() ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json{};
}
nlohmann::json BuildWeldJobJson(const std::string& job_id, const std::array<double, 3>& hm, const std::array<double, 4>& hq, const std::string& rname) {
    const double c = 0.70710678118654752440, s = -0.70710678118654752440;
    const double qw = c * hq[0] - s * hq[3], qx = c * hq[1] - s * hq[2], qy = c * hq[2] + s * hq[1], qz = c * hq[3] + s * hq[0];
    return nlohmann::json{{"schema_version", "weld-job/0.1"}, {"job_id", job_id},
        {"source_provenance", {{"project_id", "p_u5"}, {"scan_asset_id", "s_u5"}, {"scan_revision", 5}, {"producer", "cypweld"}, {"producer_version", "0.1.0"}, {"content_hash", "sha256:e405cafe"}}},
        {"units", {{"length", "mm"}, {"angle", "rad"}, {"feed", "mm_s"}}},
        {"workpiece_frame", {{"frame_id", "wp_u5"}, {"parent", "base"}, {"transform_parent_to_frame", {0.0, -1.0, 0.0, hm[0], 1.0, 0.0, 0.0, hm[1], 0.0, 0.0, 1.0, hm[2], 0.0, 0.0, 0.0, 1.0}}}},
        {"seams", nlohmann::json::array({{{"seam_id", "sm1"}, {"review_status", "accepted"}, {"geometry", {{"type", "polyline3d"}, {"frame_id", "wp_u5"}, {"points", {{0.0, 0.0, 0.0}, {20.0, 0.0, 0.0}}}}}}})},
        {"torch_path", {{"status", "proposal"}, {"frame_id", "wp_u5"}, {"samples", nlohmann::json::array({
            {{"position_mm", {0.0, 0.0, 10.0}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}}, {"approach", true}, {"retract", false}, {"process", {{"travel_speed_mm_s", 180.0}}}},
            {{"position_mm", {0.0, 0.0, 0.0}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}}, {"approach", false}, {"retract", false}, {"process", {{"travel_speed_mm_s", 180.0}}}},
            {{"position_mm", {20.0, 0.0, 0.0}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}}, {"approach", false}, {"retract", false}, {"process", {{"travel_speed_mm_s", 180.0}}}},
            {{"position_mm", {20.0, 0.0, 10.0}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}}, {"approach", false}, {"retract", true}, {"process", {{"travel_speed_mm_s", 180.0}}}}})}}},
        {"robot_requirements", {{"tcp_id", "welding_torch"}, {"robot_package_id", rname}, {"external_axes", nlohmann::json::array()}}},
        {"validation", {{"geometry_checked", true}, {"ik_checked", false}, {"collision_checked", false}}}};
}
nlohmann::json CommissionAndSeedWeldDoc(zmq::socket_t& req, const std::filesystem::path& jobs_dir, const std::string& job_id, int64_t& ts) {
    EXPECT_TRUE(SendReq(req, MakeReq("SELECT_ROBOT_MODEL", "cm1", ts++, {{"model_id", "robot_package_e2_valid"}}))["payload"].value("ok", false));
    EXPECT_TRUE(SendReq(req, MakeReq("START_HOMING", "cm2", ts++))["payload"].value("ok", false));
    for (int i = 0; i < 300 && !(SendReq(req, MakeReq("GET_STATUS", "cmh", ts++))["payload"].value("is_homed", false)); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(15));
    EXPECT_TRUE(SendReq(req, MakeReq("RECORD_WAYPOINT", "cmw", ts++, {{"kind", "CARTESIAN"}, {"speed_scale", 0.25}}))["payload"].value("ok", false));
    EXPECT_TRUE(SendReq(req, MakeReq("SAVE_TEACH_PATH", "cms", ts++, {{"job_id", "seed_" + job_id}, {"clear_after_save", true}}))["payload"].value("ok", false));
    WaypointJob seed{}; EXPECT_EQ(JobManager::ReadJobFromFile(jobs_dir / ("seed_" + job_id + ".json"), seed), JobStatus::OK);
    return BuildWeldJobJson(job_id, seed.waypoints.front().pos_mm, seed.waypoints.front().quat_wxyz, seed.robot_name);
}
#ifdef _WIN32
struct SubprocessHandle {
    PROCESS_INFORMATION pi{}; bool started = false;
    ~SubprocessHandle() { if (started) { if (WaitForSingleObject(pi.hProcess, 0) == WAIT_TIMEOUT) TerminateProcess(pi.hProcess, 99); CloseHandle(pi.hThread); CloseHandle(pi.hProcess); } }
};
bool SpawnDaemonWin32(const std::wstring& cmdline, SubprocessHandle& out) {
    STARTUPINFOW si{}; si.cb = sizeof(si); std::vector<wchar_t> cmd(cmdline.begin(), cmdline.end()); cmd.push_back(L'\0');
    return CreateProcessW(nullptr, cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &out.pi) && (out.started = true);
}
#endif
TEST(WeldDaemonIpcR3Test, UnitImportRecipeWeaveT1DryRunPauseResumeAndPhaseOrdering) {
    const auto base = MakeScratch("inproc_weld"), jobs_dir = base / "jobs", data_dir = base / "data"; std::filesystem::create_directories(jobs_dir);
    ControllerDaemonConfig cfg{}; cfg.rep_endpoint = "tcp://127.0.0.1:0"; cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR; cfg.jobs_dir = jobs_dir; cfg.data_root = data_dir;
    cfg.session_id = "sess_u5_unit"; cfg.cycle_sleep_us = 200; cfg.pub_heartbeat_cycles = 40;
    ControllerDaemonHost host(cfg); ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1;
    { std::ofstream out(jobs_dir / "weld_u5_01.json", std::ios::binary); out << CommissionAndSeedWeldDoc(req, jobs_dir, "weld_u5_01", ts).dump(2); }
    ASSERT_EQ(SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp1", ts++, {{"job_id", "weld_u5_01"}}))["type"], "WELD_JOB_IMPORTED");
    EXPECT_EQ(SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp-bad", ts++, {{"job_id", "missing_job"}}))["type"], "ERROR");
    // G-06 / FI-01 (08-D §4.2): failed candidate IMPORT_WELD_JOB preserves previously staged job
    EXPECT_TRUE(SendReq(req, MakeReq("GET_WELD_STATE", "ws-clr", ts++))["payload"].value("has_weld_job", false));
    EXPECT_EQ(SendReq(req, MakeReq("GET_STATUS", "st-clr", ts++))["payload"].value("job_state", ""), "PREFLIGHT_OK");
    ASSERT_EQ(SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp2", ts++, {{"job_id", "weld_u5_01"}}))["type"], "WELD_JOB_IMPORTED");
    EXPECT_EQ(SendReq(req, MakeReq("START_JOB", "no-rec", ts++, {{"allow_t1_dry_run", true}}))["type"], "ERROR");
    EXPECT_EQ(SendReq(req, MakeReq("SET_WELD_RECIPE", "ambig", ts++, {{"recipe_id", "mig_u5"}, {"wire_feed_mm_min", 6500.0}, {"voltage_v", 21.5}, {"current_a", 185.0}, {"travel_speed_mm_s", 180.0}, {"preflow_ms", 2.0}, {"preflow_ns", 2000000ULL}}))["type"], "ERROR");
    ASSERT_EQ(SendReq(req, MakeReq("SET_WELD_RECIPE", "rec", ts++, {{"recipe_id", "mig_u5"}, {"wire_feed_mm_min", 6500.0}, {"voltage_v", 21.5}, {"current_a", 185.0}, {"travel_speed_mm_s", 180.0}, {"crater_wire_feed_mm_min", 4000.0}, {"crater_voltage_v", 18.0}, {"preflow_ms", 2.0}, {"crater_fill_ms", 5.0}, {"postflow_ms", 6.0}}))["type"], "WELD_RECIPE_ACK");
    ASSERT_EQ(SendReq(req, MakeReq("WEAVE_CONFIG", "wv", ts++, {{"pattern", "SINUSOIDAL"}, {"amplitude_mm", 0.8}, {"wavelength_mm", 20.0}, {"lateral_dir_base", {1.0, 0.0, 0.0}}}))["type"], "WEAVE_ACK");
    EXPECT_EQ(SendReq(req, MakeReq("WELD_ARC_START", "t1-forbid", ts++))["type"], "ERROR");
    ASSERT_EQ(SendReq(req, MakeReq("START_JOB", "t1-dry", ts++, {{"allow_t1_dry_run", true}}))["type"], "JOB_STARTED");
    for (int i = 0; i < 600; ++i) {
        const auto ws = SendReq(req, MakeReq("GET_WELD_STATE", "ws-t1", ts++))["payload"]; EXPECT_FALSE(ws.value("arc_on", true) || ws.value("arc_cmd", true));
        if (SendReq(req, MakeReq("GET_STATUS", "st-t1", ts++))["payload"].value("job_state", "") == "COMPLETED") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    ASSERT_EQ(SendReq(req, MakeReq("GET_STATUS", "st-t1-done", ts++))["payload"].value("job_state", ""), "COMPLETED");
    ASSERT_EQ(SendReq(req, MakeReq("SET_OPERATION_MODE", "m-auto", ts++, {{"mode", "AUTO"}}))["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendReq(req, MakeReq("START_JOB", "auto-run", ts++, {{"allow_t1_dry_run", false}}))["type"], "JOB_STARTED");
    bool saw_live_arc = false, paused_once = false, saw_retract_no_arc = false;
    for (int i = 0; i < 800; ++i) {
        const auto ws = SendReq(req, MakeReq("GET_WELD_STATE", "ws-a", ts++))["payload"], st = SendReq(req, MakeReq("GET_STATUS", "st-a", ts++))["payload"];
        const std::size_t seg = st.value("current_segment", 0u), tot = st.value("total_segments", 0u);
        if (seg <= 1u) EXPECT_FALSE(ws.value("arc_on", true));
        if (ws.value("arc_on", false)) {
            saw_live_arc = true; EXPECT_TRUE(ws["measured"].value("current_a", 0.0) > 100.0 && ws["requested"].value("current_a", 0.0) != ws["measured"].value("current_a", 0.0));
            if (!paused_once) {
                paused_once = true; ASSERT_EQ(SendReq(req, MakeReq("PAUSE_JOB", "pz", ts++))["type"], "JOB_PAUSED");
                for (int w = 0; w < 100 && SendReq(req, MakeReq("GET_STATUS", "pzw", ts++))["payload"].value("job_state", "") != "PAUSED"; ++w) std::this_thread::sleep_for(std::chrono::milliseconds(10));
                const auto ws_pz = SendReq(req, MakeReq("GET_WELD_STATE", "wspz", ts++))["payload"];
                EXPECT_TRUE(!ws_pz.value("arc_cmd", true) && ws_pz.value("weld_state", "") != "FAULT_LATCHED");
                ASSERT_EQ(SendReq(req, MakeReq("RESUME_JOB", "rs", ts++))["type"], "JOB_RESUMED"); continue;
            }
        }
        if (tot > 0u && seg + 1u == tot && st.value("job_state", "") == "RUNNING" && ws.value("weld_state", "") == "IDLE") { EXPECT_FALSE(ws.value("arc_on", true) || ws.value("arc_cmd", true)); saw_retract_no_arc = true; }
        if (st.value("job_state", "") == "COMPLETED" && ws.value("weld_state", "") == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(saw_live_arc && paused_once && saw_retract_no_arc);
    EXPECT_EQ(SendReq(req, MakeReq("GET_STATUS", "st-a-done", ts++))["payload"].value("job_state", ""), "COMPLETED");
    EXPECT_EQ(SendReq(req, MakeReq("GET_WELD_STATE", "ws-a-done", ts++))["payload"].value("weld_state", ""), "IDLE");
    EXPECT_EQ(SendReq(req, MakeReq("WELD_ARC_STOP", "stop-idle", ts++))["type"], "WELD_STATE");
    req.close(); ASSERT_EQ(host.Stop(), DaemonStatus::OK);
    std::vector<WeldProcessRecord> d3_recs; ASSERT_EQ(WeldProcessLogger::ReadRecordsJsonl(data_dir / "sessions" / "sess_u5_unit" / "weld_process.jsonl", d3_recs), LogStatus::OK);
    bool saw_pre = false, saw_cra = false, saw_post = false;
    for (const auto& r : d3_recs) { if (r.dry_run) EXPECT_FALSE(r.arc_on); saw_pre |= (r.state == WeldState::PREFLOW); saw_cra |= (r.state == WeldState::CRATER_FILL); saw_post |= (r.state == WeldState::POSTFLOW); }
    EXPECT_TRUE(saw_pre && saw_cra && saw_post);
}

TEST(WeldDaemonIpcR3Test, PropertyRandomizedCoordinatorSafetyInvariants) {
    const auto base = MakeScratch("prop_weld"), jobs_dir = base / "jobs"; std::filesystem::create_directories(jobs_dir);
    SimulatedFeedbackPort fb{}; SimulatedWeldProcessPort wp{}; MotionSimRunner runner(fb); JobManager jobs(runner);
    const IpcWorkspaceConfig wsc{ROBOTCONTROLLER_FIXTURE_DIR, jobs_dir, {}};
    WeldWorkflowCoordinator coord(runner, jobs, wp, wsc, nullptr); IpcDispatcher disp(runner, jobs, wsc, nullptr); disp.SetWeldCoordinator(&coord);
    int64_t ts = 1;
    auto call = [&](const std::string& t, const nlohmann::json& p = nlohmann::json::object()) { return nlohmann::json::parse(disp.HandleRawRequest(MakeReq(t, "pr-" + std::to_string(ts), ts, p)), nullptr, false); };
    ASSERT_TRUE(call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}})["payload"].value("ok", false));
    ASSERT_TRUE(call("START_HOMING")["payload"].value("ok", false)); ASSERT_EQ(runner.RunUntilSettled(10000), MotionStatus::OK);
    ASSERT_TRUE(call("RECORD_WAYPOINT", {{"kind", "JOINT"}, {"speed_scale", 0.20}})["payload"].value("ok", false));
    ASSERT_TRUE(call("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", 0.08}, {"speed_scale", 0.10}})["payload"].value("ok", false));
    ASSERT_EQ(runner.RunUntilSettled(10000), MotionStatus::OK);
    ASSERT_TRUE(call("RECORD_WAYPOINT", {{"kind", "JOINT"}, {"speed_scale", 0.20}})["payload"].value("ok", false));
    ASSERT_TRUE(call("SAVE_TEACH_PATH", {{"job_id", "plain_u5"}, {"clear_after_save", true}})["payload"].value("ok", false));
    ASSERT_TRUE(call("SET_WELD_RECIPE", {{"recipe_id", "r_prop"}, {"wire_feed_mm_min", 5500.0}, {"voltage_v", 20.0}, {"current_a", 160.0}, {"travel_speed_mm_s", 150.0}, {"crater_wire_feed_mm_min", 3500.0}, {"crater_voltage_v", 17.0}, {"crater_fill_ms", 4.0}, {"postflow_ms", 3.0}})["payload"].value("ok", false));
    ASSERT_TRUE(call("SET_OPERATION_MODE", {{"mode", "AUTO"}})["payload"].value("ok", false));
    ASSERT_TRUE(call("LOAD_JOB", {{"job_id", "plain_u5"}})["payload"].value("ok", false));
    ASSERT_TRUE(call("START_JOB")["payload"].value("ok", false));
    ASSERT_EQ(call("WELD_ARC_START")["type"], "WELD_STATE");
    ASSERT_EQ(call("WELD_ARC_STOP")["type"], "WELD_STATE");
    wp.SetPowerSourceFault(true);
    EXPECT_EQ(call("WELD_ARC_START")["type"], "ERROR");
    EXPECT_TRUE(coord.IsWeldFaultLatched() && (jobs.State() == JobState::STOPPING || jobs.State() == JobState::ABORTED));
    wp.SetPowerSourceFault(false); ASSERT_EQ(jobs.RunJobUntilHalted(5000), JobStatus::OK);
    ASSERT_TRUE(call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}})["payload"].value("ok", false));

    std::mt19937 rng(0xE4059911u);
    for (int step = 0; step < 300; ++step, ++ts) {
        const uint32_t act = rng() % 8u;
        if (act == 0u) (void)call("LOAD_JOB", {{"job_id", "plain_u5"}});
        else if (act == 1u) { const bool fl = coord.IsWeldFaultLatched(); const auto r = call("START_JOB", {{"allow_t1_dry_run", runner.Mode() == OperationMode::MANUAL_T1}}); if (fl) EXPECT_EQ(r["type"], "ERROR"); }
        else if (act == 2u) (void)call("WELD_ARC_START", {{"dry_run", runner.Mode() == OperationMode::MANUAL_T1}});
        else if (act == 3u) (void)call("WELD_ARC_STOP");
        else if (act == 4u) (void)call("PAUSE_JOB");
        else if (act == 5u) (void)call("STOP_JOB");
        else if (act == 6u) (void)call("SET_SPEED_OVERRIDE", {{"override_pct", (rng() % 3u == 0u) ? 0.0 : 1.0}});
        else { wp.SetGasPressureOk(rng() % 4u != 0u); (void)call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}}); }
        for (int c = 0; c < 4; ++c) {
            if (!coord.IsHoldingMotionForSeamEnd()) {
                if (jobs.State() == JobState::RUNNING || jobs.State() == JobState::PAUSING || jobs.State() == JobState::STOPPING) (void)jobs.StepJob();
                else if (runner.State() != RunnerState::FAULT_LATCHED) (void)runner.StepCycle();
            }
            ASSERT_EQ(coord.StepWeldCycle(), LogStatus::OK);
            const auto& cmd = coord.ProcessController().LastCommand();
            if (runner.Mode() == OperationMode::MANUAL_T1 || cmd.dry_run_active || runner.SpeedOverride() <= 0.0 || coord.IsWeldFaultLatched()) EXPECT_FALSE(cmd.arc_enable_cmd);
        }
    }
}

TEST(WeldDaemonIpcR3Test, SubprocessFaultInterlocksPubD3FuzzAndTiming) {
#ifdef _WIN32
    const auto base = MakeScratch("sub_weld"), jobs_dir = base / "jobs", data_dir = base / "data", pins_dir = base / "pins";
    const auto ready_file = base / "ready.json", stop_file = base / "stop.flag";
    std::filesystem::create_directories(jobs_dir); std::filesystem::create_directories(pins_dir);
    const std::wstring cmd = L"\"" + std::filesystem::path(ROBOTCONTROLLER_DAEMON_EXE).wstring() + L"\"" +
        L" --rep tcp://127.0.0.1:0 --pub tcp://127.0.0.1:0 --packages-dir \"" + std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR).wstring() + L"\"" +
        L" --jobs-dir \"" + jobs_dir.wstring() + L"\" --data-root \"" + data_dir.wstring() + L"\" --session-id sess_u5_sub --ready-file \"" + ready_file.wstring() +
        L"\" --stop-file \"" + stop_file.wstring() + L"\" --sim-pin-dir \"" + pins_dir.wstring() + L"\" --cycle-sleep-us 250 --pub-heartbeat-cycles 30";
    SubprocessHandle proc{}; ASSERT_TRUE(SpawnDaemonWin32(cmd, proc));
    nlohmann::json ready_doc;
    for (int i = 0; i < 400; ++i) {
        if (std::filesystem::exists(ready_file)) { std::ifstream in(ready_file, std::ios::binary); auto j = nlohmann::json::parse(in, nullptr, false); if (j.is_object() && j.contains("rep_endpoint")) { ready_doc = std::move(j); break; } }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(ready_doc.is_object());

    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req), sub(ctx, zmq::socket_type::sub);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000); sub.set(zmq::sockopt::linger, 0); sub.set(zmq::sockopt::subscribe, "");
    req.connect(ready_doc["rep_endpoint"].get<std::string>()); sub.connect(ready_doc["pub_endpoint"].get<std::string>());
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    int64_t ts = 1;
    ASSERT_EQ(SendReq(req, MakeReq("IMPORT_WELD_JOB", "simp", ts++, {{"weld_job", CommissionAndSeedWeldDoc(req, jobs_dir, "weld_sub_01", ts)}}))["type"], "WELD_JOB_IMPORTED");
    ASSERT_EQ(SendReq(req, MakeReq("SET_WELD_RECIPE", "srec", ts++, {{"recipe_id", "mig_sub"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 20.5}, {"current_a", 175.0}, {"travel_speed_mm_s", 180.0}, {"crater_wire_feed_mm_min", 3800.0}, {"crater_voltage_v", 17.5}, {"preflow_ms", 2.0}, {"crater_fill_ms", 3.0}, {"postflow_ms", 2.0}}))["type"], "WELD_RECIPE_ACK");
    ASSERT_EQ(SendReq(req, MakeReq("SET_OPERATION_MODE", "sauto", ts++, {{"mode", "AUTO"}}))["type"], "OPERATION_MODE_CHANGED");

    auto wait_arc = [&]() { for (int i = 0; i < 400; ++i) { if (SendReq(req, MakeReq("GET_WELD_STATE", "swa", ts++))["payload"].value("arc_on", false)) return true; std::this_thread::sleep_for(std::chrono::milliseconds(5)); } return false; };
    ASSERT_EQ(SendReq(req, MakeReq("START_JOB", "srun1", ts++, {{"allow_t1_dry_run", false}}))["type"], "JOB_STARTED");
    ASSERT_TRUE(wait_arc());
    ASSERT_TRUE(SendReq(req, MakeReq("SET_SPEED_OVERRIDE", "sov0", ts++, {{"override_pct", 0.0}}))["payload"].value("ok", false));
    const auto ws_hold = SendReq(req, MakeReq("GET_WELD_STATE", "swh", ts++))["payload"];
    EXPECT_TRUE(!ws_hold.value("arc_cmd", true) && ws_hold.value("fault_code", "") == "FEED_HOLD_ABORT");
    ASSERT_TRUE(SendReq(req, MakeReq("SET_SPEED_OVERRIDE", "sov1", ts++, {{"override_pct", 1.0}}))["payload"].value("ok", false));
    for (int i = 0; i < 200 && SendReq(req, MakeReq("GET_STATUS", "swi", ts++))["payload"].value("runner_state", "") != "IDLE"; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(15));
    ASSERT_TRUE(SendReq(req, MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "sack1", ts++, {{"operator_confirmed", true}}))["payload"].value("ok", false));

    auto check_pin_fault = [&](const char* assert_pin, const char* rel_pin, const char* expected_fc) {
        ASSERT_EQ(SendReq(req, MakeReq("START_JOB", "srun-flt", ts++, {{"allow_t1_dry_run", false}}))["type"], "JOB_STARTED");
        ASSERT_TRUE(wait_arc());
        { std::ofstream(pins_dir / assert_pin, std::ios::binary) << "1"; }
        bool saw_fc = false, saw_pub = false;
        for (int i = 0; i < 200; ++i) {
            const auto ws = SendReq(req, MakeReq("GET_WELD_STATE", "swf", ts++))["payload"];
            if (ws.value("fault_code", "") == expected_fc) { saw_fc = true; EXPECT_FALSE(ws.value("arc_cmd", true)); }
            zmq::message_t pmsg;
            while (sub.recv(pmsg, zmq::recv_flags::dontwait).has_value()) {
                const auto pj = nlohmann::json::parse(pmsg.to_string(), nullptr, false);
                if (pj.is_object() && pj.value("type", "") == "WELD_STATE" && pj["payload"].value("fault_code", "") == expected_fc) saw_pub = true;
            }
            if (saw_fc && saw_pub && SendReq(req, MakeReq("GET_STATUS", "sst", ts++))["payload"].value("runner_state", "") == "IDLE") break;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        EXPECT_TRUE(saw_fc && saw_pub);
        const std::string jst = SendReq(req, MakeReq("GET_STATUS", "sjst", ts++))["payload"].value("job_state", "");
        EXPECT_TRUE(jst == "ABORTED" || jst == "STOPPING");
        EXPECT_FALSE(SendReq(req, MakeReq("START_JOB", "sblk", ts++))["payload"].value("ok", true));
        { std::ofstream(pins_dir / rel_pin, std::ios::binary) << "1"; }
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        ASSERT_TRUE(SendReq(req, MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "sack", ts++, {{"operator_confirmed", true}}))["payload"].value("ok", false));
    };
    check_pin_fault("weld_arc_loss", "weld_arc_release", "ARC_LOSS");
    check_pin_fault("weld_gas_loss", "weld_gas_release", "GAS_LOSS");

    ASSERT_EQ(SendReq(req, MakeReq("START_JOB", "srun3", ts++, {{"allow_t1_dry_run", false}}))["type"], "JOB_STARTED");
    for (int i = 0; i < 600 && SendReq(req, MakeReq("GET_STATUS", "sfin", ts++))["payload"].value("job_state", "") != "COMPLETED"; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(25));
    for (int i = 0; i < 60 && SendReq(req, MakeReq("GET_WELD_STATE", "swfin", ts++))["payload"].value("weld_state", "") != "IDLE"; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(15));
    EXPECT_EQ(SendReq(req, MakeReq("GET_STATUS", "sfin2", ts++))["payload"].value("job_state", ""), "COMPLETED");

    std::mt19937 rng(0xE405F055u);
    for (int i = 0; i < 500; ++i) {
        const uint32_t v = rng(), k = v % 5u;
        const std::string fz = (k == 0u) ? ("{bad_weld_" + std::to_string(v))
            : (k == 1u) ? MakeReq("SET_WELD_RECIPE", "fz-r" + std::to_string(i), ts++, {{"recipe_id", (v & 1u) ? "CON" : "r"}, {"wire_feed_mm_min", -1.0 * static_cast<double>((v % 900u) + 1u)}, {"voltage_v", static_cast<double>(70u + (v % 500u))}, {"current_a", 0.0}, {"travel_speed_mm_s", 9999.0}})
            : (k == 2u) ? MakeReq("WEAVE_CONFIG", "fz-w" + std::to_string(i), ts++, {{"pattern", "BOGUS_" + std::to_string(v % 99u)}, {"amplitude_mm", -0.5 * static_cast<double>((v % 50u) + 1u)}})
            : (k == 3u) ? MakeReq("IMPORT_WELD_JOB", "fz-i" + std::to_string(i), ts++, {{"job_id", "../esc_" + std::to_string(v % 999u)}})
                        : MakeReq("BYPASS_WELD_FAULT_" + std::to_string(v % 20u), "fz-s" + std::to_string(i), ts++);
        EXPECT_EQ(SendReq(req, fz)["type"], "ERROR");
    }
    EXPECT_EQ(SendReq(req, MakeReq("PING", "post-fz", ts++))["type"], "PONG");
    sub.close(); req.close();
    { std::ofstream(stop_file, std::ios::binary) << "stop"; }
    ASSERT_EQ(WaitForSingleObject(proc.pi.hProcess, 8000), WAIT_OBJECT_0);
    DWORD exit_code = 99; ASSERT_TRUE(GetExitCodeProcess(proc.pi.hProcess, &exit_code)); EXPECT_EQ(exit_code, 0u);
    const auto sdir = data_dir / "sessions" / "sess_u5_sub";
    std::vector<WeldProcessRecord> d3; std::vector<OperatorEvent> d7; std::vector<UiEvent> d8; std::vector<SafetyEventRecord> d10;
    ASSERT_EQ(WeldProcessLogger::ReadRecordsJsonl(sdir / "weld_process.jsonl", d3), LogStatus::OK);
    ASSERT_EQ(SessionEventLogger::ReadOperatorEventsJsonl(sdir / "operator_events.jsonl", d7), LogStatus::OK);
    ASSERT_EQ(SessionEventLogger::ReadUiEventsJsonl(sdir / "ui_events.jsonl", d8), LogStatus::OK);
    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(sdir / "safety_events.jsonl", d10), LogStatus::OK);
    EXPECT_TRUE(d3.size() > 10u && d7.size() >= 4u && d8.size() >= 500u && d10.size() >= 3u);
    std::ifstream rep_in(sdir / "weld_session_report.json", std::ios::binary);
    const auto rep = nlohmann::json::parse(rep_in, nullptr, false);
    ASSERT_TRUE(rep.is_object() && rep.value("fault_aborts", 0u) >= 3u && rep.value("arc_on_cycles", 0u) > 0u);
    ControllerDaemonConfig tcfg{}; tcfg.rep_endpoint = "tcp://127.0.0.1:0"; tcfg.pub_endpoint = "tcp://127.0.0.1:0";
    tcfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR; tcfg.jobs_dir = jobs_dir; tcfg.cycle_sleep_us = 250;
    ControllerDaemonHost thost(tcfg); ASSERT_EQ(thost.StartAsync(), DaemonStatus::OK);
    zmq::socket_t treq(ctx, zmq::socket_type::req); treq.set(zmq::sockopt::linger, 0); treq.connect(thost.BoundRepEndpoint());
    std::vector<double> rtt_us(200);
    for (std::size_t i = 0; i < rtt_us.size(); ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(SendReq(treq, MakeReq("GET_WELD_STATE", "rtt-" + std::to_string(i), ts++))["type"], "WELD_STATE");
        rtt_us[i] = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    }
    treq.close(); ASSERT_EQ(thost.Stop(), DaemonStatus::OK);
    std::sort(rtt_us.begin(), rtt_us.end());
    std::printf("[WELD_DAEMON_RTT_US] count=%zu p50_us=%.1f p99_us=%.1f\n", rtt_us.size(), rtt_us[100], rtt_us[198]);
    EXPECT_TRUE(rtt_us[100] < 10000.0 && rtt_us[198] < 50000.0);
#else
    GTEST_SKIP() << "Windows CreateProcessW harness; POSIX subprocess harness tracked under PENDING_LINUX_HW";
#endif
}
}  // namespace
