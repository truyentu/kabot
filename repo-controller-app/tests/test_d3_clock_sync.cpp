#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/dataplane/WeldProcessLogger.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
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

std::atomic<uint64_t> g_b11_seq{1ULL};
std::filesystem::path MakeScratch(const char* tag) {
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
           ("b11u1_" + std::string(tag) + "_" + std::to_string(DefaultMonotonicNowNs()) + "_" +
            std::to_string(g_b11_seq.fetch_add(1ULL)));
}
nlohmann::json SendIpc(zmq::socket_t& req, const std::string& type, const std::string& cid, int64_t& ts,
                       nlohmann::json payload = nlohmann::json::object()) {
    const std::string raw = nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type}, {"correlation_id", cid},
                                           {"ts_ms", ts++}, {"payload", payload.is_null() ? nlohmann::json::object() : std::move(payload)}}.dump();
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    return req.recv(rep, zmq::recv_flags::none) ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json::object();
}
DiskSpaceSample HealthyDiskProbe(const std::filesystem::path&) noexcept { return {100ULL << 30, 50ULL << 30, true}; }

uint64_t NearestSkewNs(const std::vector<JointStateRecord>& d1, uint64_t ts) {
    auto it = std::lower_bound(d1.begin(), d1.end(), ts, [](const JointStateRecord& r, uint64_t t) { return r.ts_ns < t; });
    uint64_t best = UINT64_MAX;
    if (it != d1.end()) best = std::min(best, it->ts_ns - ts);
    if (it != d1.begin()) best = std::min(best, ts - std::prev(it)->ts_ns);
    return best;
}

nlohmann::json BuildWeldJobDoc(const std::string& job_id, const std::array<double, 3>& hm,
                               const std::array<double, 4>& hq, const std::string& rname) {
    const double c = 0.70710678118654752440, s = -0.70710678118654752440;
    const double qw = c * hq[0] - s * hq[3], qx = c * hq[1] - s * hq[2], qy = c * hq[2] + s * hq[1], qz = c * hq[3] + s * hq[0];
    return nlohmann::json{
        {"schema_version", "weld-job/0.1"}, {"job_id", job_id},
        {"source_provenance", {{"project_id", "p_b11"}, {"scan_asset_id", "s_b11"}, {"scan_revision", 1},
                               {"producer", "cypweld"}, {"producer_version", "0.1.0"}, {"content_hash", "sha256:b1101d3"}}},
        {"units", {{"length", "mm"}, {"angle", "rad"}, {"feed", "mm_s"}}},
        {"workpiece_frame", {{"frame_id", "wp_b11"}, {"parent", "base"},
                             {"transform_parent_to_frame", {0.0, -1.0, 0.0, hm[0], 1.0, 0.0, 0.0, hm[1], 0.0, 0.0, 1.0, hm[2], 0.0, 0.0, 0.0, 1.0}}}},
        {"seams", nlohmann::json::array({{{"seam_id", "sm1"}, {"review_status", "accepted"},
                                          {"geometry", {{"type", "polyline3d"}, {"frame_id", "wp_b11"},
                                                        {"points", {{0.0, 0.0, 0.0}, {18.0, 0.0, 0.0}}}}}}})},
        {"torch_path", {{"status", "proposal"}, {"frame_id", "wp_b11"}, {"samples", nlohmann::json::array({
            {{"position_mm", {0.0, 0.0, 10.0}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}}, {"approach", true}, {"retract", false}, {"process", {{"travel_speed_mm_s", 200.0}}}},
            {{"position_mm", {0.0, 0.0, 0.0}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}}, {"approach", false}, {"retract", false}, {"process", {{"travel_speed_mm_s", 200.0}}}},
            {{"position_mm", {18.0, 0.0, 0.0}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}}, {"approach", false}, {"retract", false}, {"process", {{"travel_speed_mm_s", 200.0}}}},
            {{"position_mm", {18.0, 0.0, 10.0}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}}, {"approach", false}, {"retract", true}, {"process", {{"travel_speed_mm_s", 200.0}}}}})}}},
        {"robot_requirements", {{"tcp_id", "welding_torch"}, {"robot_package_id", rname}, {"external_axes", nlohmann::json::array()}}},
        {"validation", {{"geometry_checked", true}, {"ik_checked", false}, {"collision_checked", false}}}};
}

#ifdef _WIN32
struct Subproc {
    PROCESS_INFORMATION pi{};
    bool started = false;
    ~Subproc() {
        if (started) {
            if (WaitForSingleObject(pi.hProcess, 0) == WAIT_TIMEOUT) TerminateProcess(pi.hProcess, 99);
            CloseHandle(pi.hThread);
            CloseHandle(pi.hProcess);
        }
    }
};
bool SpawnWin32(const std::wstring& cmdline, Subproc& out) {
    STARTUPINFOW si{};
    si.cb = sizeof(si);
    std::vector<wchar_t> buf(cmdline.begin(), cmdline.end());
    buf.push_back(L'\0');
    return CreateProcessW(nullptr, buf.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &out.pi) &&
           (out.started = true);
}
void WriteAtomicFile(const std::filesystem::path& target, const std::string& content) {
    auto tmp = target;
    tmp += ".tmp";
    { std::ofstream out(tmp, std::ios::binary | std::ios::trunc); out << content; out.flush(); }
    BOOL ok = FALSE;
    for (int a = 0; a < 20 && !ok; ++a) {
        ok = MoveFileExW(tmp.c_str(), target.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH);
        if (!ok) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_NE(ok, 0);
}
#endif
}  // namespace

TEST(D3ClockSyncR3Test, UnitFullFiveStreamSyncUnder1msAndNegativeInitialModel) {
    const auto base = MakeScratch("sync");
    const auto pkg_dir = base / "pkgs", jobs_dir = base / "jobs", tools_dir = base / "tools", data_dir = base / "data", pin_dir = base / "pins";
    std::filesystem::create_directories(pkg_dir);
    std::filesystem::create_directories(jobs_dir);
    std::filesystem::create_directories(tools_dir);
    std::filesystem::create_directories(pin_dir);
    std::filesystem::copy_file(std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml",
                               pkg_dir / "robot_package_e2_valid.yaml");
    { std::ofstream(pkg_dir / "corrupt_init_pkg.yaml", std::ios::binary) << "robot: [broken_yaml:\n"; }

    // SessionEventLogger::DrainRecentEventTs resets across pre-open safety log, OpenSession, and CloseSession
    {
        SessionEventLogger sl(base / "drain_data");
        ASSERT_EQ(sl.LogSafetyEvent({0, "CRITICAL", "PRE_OPEN", "HOLD", "hint", "c0", 1, -1, 0.0, 0.0}), LogStatus::OK);
        uint64_t buf[4]{};
        EXPECT_EQ(sl.DrainRecentEventTs(nullptr, 4u), 0u);
        ASSERT_EQ(sl.OpenSession({"s_drain_1", "r", "t", "op", "", 0, true}), LogStatus::OK);
        EXPECT_EQ(sl.DrainRecentEventTs(buf, 4u), 0u);
        ASSERT_EQ(sl.LogUiEvent({0, "ui", "PING", "c1", "ACCEPT", "OK"}), LogStatus::OK);
        ASSERT_EQ(sl.CloseSession(), LogStatus::OK);
        ASSERT_EQ(sl.OpenSession({"s_drain_2", "r", "t", "op", "", 0, true}), LogStatus::OK);
        EXPECT_EQ(sl.DrainRecentEventTs(buf, 4u), 0u);
        ASSERT_EQ(sl.CloseSession(), LogStatus::OK);
    }

    // Negative initial_model_id (bad path, DOS name, missing file, existing corrupt YAML) & stride > 1000
    for (const char* bad_id : {"../escape", "CON", "missing_robot_yaml", "corrupt_init_pkg"}) {
        ControllerDaemonConfig bad{};
        bad.rep_endpoint = "tcp://127.0.0.1:0";
        bad.pub_endpoint = "tcp://127.0.0.1:0";
        bad.packages_dir = pkg_dir;
        bad.jobs_dir = jobs_dir;
        bad.data_root = base / ("bad_data_" + std::string(bad_id[0] == '.' ? "esc" : bad_id));
        bad.ready_file = base / "bad_ready.json";
        bad.initial_model_id = bad_id;
        EXPECT_EQ(ControllerDaemonHost(bad).StartAsync(), DaemonStatus::INVALID_CONFIG);
        EXPECT_FALSE(std::filesystem::exists(bad.ready_file));
    }
    {
        ControllerDaemonConfig bad_st{};
        bad_st.rep_endpoint = "tcp://127.0.0.1:0";
        bad_st.pub_endpoint = "tcp://127.0.0.1:0";
        bad_st.packages_dir = pkg_dir;
        bad_st.jobs_dir = jobs_dir;
        bad_st.d1_decimation_stride = 1001;
        EXPECT_EQ(ControllerDaemonHost(bad_st).StartAsync(), DaemonStatus::INVALID_CONFIG);
    }

    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = pkg_dir;
    cfg.jobs_dir = jobs_dir;
    cfg.tools_dir = tools_dir;
    cfg.data_root = data_dir;
    cfg.sim_pin_dir = pin_dir;
    cfg.session_id = "sess_b11_sync";
    cfg.cycle_sleep_us = 200;
    cfg.d1_decimation_stride = 1;
    cfg.disk_probe_fn = &HealthyDiskProbe;
    cfg.initial_model_id = "robot_package_e2_valid";

    ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);

    zmq::context_t ctx(1);
    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0);
    req.set(zmq::sockopt::rcvtimeo, 3000);
    req.connect(host.BoundRepEndpoint());
    int64_t ts = 1;

    ASSERT_TRUE(SendIpc(req, "GET_STATUS", "s0", ts)["payload"].value("configured", false));
    ASSERT_EQ(SendIpc(req, "START_HOMING", "hm", ts).value("type", ""), "HOMING_STATE");
    for (int i = 0; i < 300 && !SendIpc(req, "GET_STATUS", "hmw", ts)["payload"].value("is_homed", false); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    ASSERT_TRUE(SendIpc(req, "RECORD_WAYPOINT", "rw", ts, {{"kind", "CARTESIAN"}, {"speed_scale", 0.25}})["payload"].value("ok", false));
    ASSERT_TRUE(SendIpc(req, "SAVE_TEACH_PATH", "sv", ts, {{"job_id", "seed_b11"}, {"clear_after_save", true}})["payload"].value("ok", false));
    WaypointJob seed{};
    ASSERT_EQ(JobManager::ReadJobFromFile(jobs_dir / "seed_b11.json", seed), JobStatus::OK);
    ASSERT_EQ(SendIpc(req, "IMPORT_WELD_JOB", "imp", ts,
                      {{"weld_job", BuildWeldJobDoc("weld_b11", seed.waypoints.front().pos_mm, seed.waypoints.front().quat_wxyz, seed.robot_name)}})
                  .value("type", ""),
              "WELD_JOB_IMPORTED");
    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "rcp", ts,
                      {{"recipe_id", "mig_b11"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0},
                       {"travel_speed_mm_s", 200.0}, {"crater_wire_feed_mm_min", 3600.0}, {"crater_voltage_v", 17.5},
                       {"preflow_ms", 2.0}, {"crater_fill_ms", 3.0}, {"postflow_ms", 3.0}})
                  .value("type", ""),
              "WELD_RECIPE_ACK");
    ASSERT_EQ(SendIpc(req, "WEAVE_CONFIG", "wv", ts, {{"pattern", "SINUSOIDAL"}, {"amplitude_mm", 0.6}, {"wavelength_mm", 18.0}})
                  .value("type", ""),
              "WEAVE_ACK");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "auto", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");

    auto wait_arc = [&]() {
        for (int i = 0; i < 400; ++i) {
            if (SendIpc(req, "GET_WELD_STATE", "wa", ts)["payload"].value("arc_on", false)) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return false;
    };

    // Live weld #1 + weld_arc_loss fault + bounded poll recovery
    ASSERT_EQ(SendIpc(req, "START_JOB", "sj1", ts, {{"allow_t1_dry_run", false}}).value("type", ""), "JOB_STARTED");
    ASSERT_TRUE(wait_arc());
    { std::ofstream(pin_dir / "weld_arc_loss", std::ios::binary) << "1"; }
    bool saw_arc_loss = false;
    for (int i = 0; i < 200; ++i) {
        const auto ws = SendIpc(req, "GET_WELD_STATE", "wf1", ts)["payload"];
        const auto st = SendIpc(req, "GET_STATUS", "sf1", ts)["payload"];
        if (ws.value("fault_code", "") == "ARC_LOSS" && st.value("runner_state", "") == "IDLE") { saw_arc_loss = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(saw_arc_loss);
    { std::ofstream(pin_dir / "weld_arc_release", std::ios::binary) << "1"; }
    bool acked = false;
    for (int i = 0; i < 100 && !acked; ++i) {
        if (SendIpc(req, "ACKNOWLEDGE_SAFETY_FAULT", "ack1", ts, {{"operator_confirmed", true}}).value("type", "") == "FAULT_ACKNOWLEDGED") acked = true;
        else std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(acked);

    // Live weld #2 -> PAUSE -> RESUME -> COMPLETED
    ASSERT_EQ(SendIpc(req, "START_JOB", "sj2", ts, {{"allow_t1_dry_run", false}}).value("type", ""), "JOB_STARTED");
    bool paused = false;
    for (int i = 0; i < 800; ++i) {
        const auto ws = SendIpc(req, "GET_WELD_STATE", "w2", ts)["payload"];
        const auto st = SendIpc(req, "GET_STATUS", "s2", ts)["payload"];
        if (!paused && ws.value("arc_on", false)) {
            paused = true;
            ASSERT_EQ(SendIpc(req, "PAUSE_JOB", "pz", ts).value("type", ""), "JOB_PAUSED");
            for (int w = 0; w < 100 && SendIpc(req, "GET_STATUS", "pzw", ts)["payload"].value("job_state", "") != "PAUSED"; ++w)
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            ASSERT_EQ(SendIpc(req, "RESUME_JOB", "rs", ts).value("type", ""), "JOB_RESUMED");
        }
        if (st.value("job_state", "") == "COMPLETED" && ws.value("weld_state", "") == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(paused);
    ASSERT_EQ(SendIpc(req, "GET_STATUS", "done", ts)["payload"].value("job_state", ""), "COMPLETED");

    // Live weld #3 -> MID-WELD graceful shutdown (exercises ShutdownOnOwnerThread settle loop + D1/D3/D7/D10 sync)
    ASSERT_EQ(SendIpc(req, "START_JOB", "sj3", ts, {{"allow_t1_dry_run", false}}).value("type", ""), "JOB_STARTED");
    ASSERT_TRUE(wait_arc());
    req.close();
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);

    const auto sdir = data_dir / "sessions" / "sess_b11_sync";
    std::vector<JointStateRecord> d1;
    std::vector<WeldProcessRecord> d3;
    std::vector<OperatorEvent> d7;
    std::vector<UiEvent> d8;
    std::vector<SafetyEventRecord> d10;
    ASSERT_EQ(JointStateLogger::ReadRecordsJsonl(sdir / "joint_states.jsonl", d1), LogStatus::OK);
    ASSERT_EQ(WeldProcessLogger::ReadRecordsJsonl(sdir / "weld_process.jsonl", d3), LogStatus::OK);
    ASSERT_EQ(SessionEventLogger::ReadOperatorEventsJsonl(sdir / "operator_events.jsonl", d7), LogStatus::OK);
    ASSERT_EQ(SessionEventLogger::ReadUiEventsJsonl(sdir / "ui_events.jsonl", d8), LogStatus::OK);
    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(sdir / "safety_events.jsonl", d10), LogStatus::OK);
    ASSERT_GT(d1.size(), 50u);
    ASSERT_GT(d3.size(), 10u);
    ASSERT_GE(d7.size(), 4u);
    ASSERT_GE(d8.size(), 10u);
    ASSERT_GE(d10.size(), 1u);

    bool saw_pre = false, saw_live = false, saw_cra = false, saw_post = false, saw_flt = false;
    uint64_t d3_max = 0, d7_max = 0, d8_max = 0, d10_max = 0;
    for (const auto& r : d3) {
        saw_pre |= (r.state == WeldState::PREFLOW);
        saw_live |= r.arc_on;
        saw_cra |= (r.state == WeldState::CRATER_FILL);
        saw_post |= (r.state == WeldState::POSTFLOW);
        saw_flt |= (r.state == WeldState::FAULT_LATCHED);
        d3_max = std::max(d3_max, NearestSkewNs(d1, r.ts_ns));
    }
    for (const auto& ev : d7) d7_max = std::max(d7_max, NearestSkewNs(d1, ev.ts_ns));
    for (const auto& ev : d8) d8_max = std::max(d8_max, NearestSkewNs(d1, ev.ts_ns));
    for (const auto& ev : d10) d10_max = std::max(d10_max, NearestSkewNs(d1, ev.ts_ns));
    std::cout << "[B11U1_5STREAM_SKEW_NS] d3_max=" << d3_max << " d7_max=" << d7_max
              << " d8_max=" << d8_max << " d10_max=" << d10_max << "\n";
    EXPECT_TRUE(saw_pre && saw_live && saw_cra && saw_post && saw_flt);
    EXPECT_LT(d3_max, 1000000ULL);
    EXPECT_LT(d7_max, 1000000ULL);
    EXPECT_LT(d8_max, 1000000ULL);
    EXPECT_LT(d10_max, 1000000ULL);

    std::ifstream m_in(sdir / "meta.json", std::ios::binary);
    const auto meta = nlohmann::json::parse(m_in);
    EXPECT_EQ(meta.value("robot_package", ""), "robot_package_e2_valid");
    std::ifstream r_in(sdir / "weld_session_report.json", std::ios::binary);
    const auto rep = nlohmann::json::parse(r_in);
    EXPECT_GT(rep.value("arc_on_cycles", 0ULL), 0ULL);
    EXPECT_GT(rep.value("arc_on_time_s", 0.0), 0.0);
    EXPECT_GT(rep.value("estimated_weld_length_m", 0.0), 0.0);
    EXPECT_GE(rep.value("fault_aborts", 0ULL), 1ULL);
}

TEST(D3ClockSyncR3Test, SubprocessCliFlagsSimDiskProbeHealthySheddingAndFailClosed) {
#ifdef _WIN32
    const auto base = MakeScratch("cli");
    const auto jobs_dir = base / "jobs", data_dir = base / "data", pin_dir = base / "pins";
    const auto ready_file = base / "ready.json", stop_file = base / "stop.flag";
    std::filesystem::create_directories(jobs_dir);
    std::filesystem::create_directories(pin_dir);

    auto run_bad_cli = [&](const std::wstring& extra) {
        Subproc p{};
        const std::wstring cmd = L"\"" + std::filesystem::path(ROBOTCONTROLLER_DAEMON_EXE).wstring() + L"\" " + extra;
        EXPECT_TRUE(SpawnWin32(cmd, p));
        EXPECT_EQ(WaitForSingleObject(p.pi.hProcess, 5000), WAIT_OBJECT_0);
        DWORD ec = 0;
        EXPECT_TRUE(GetExitCodeProcess(p.pi.hProcess, &ec));
        return ec;
    };
    EXPECT_EQ(run_bad_cli(L"--d1-decimation-stride 0"), 2u);
    EXPECT_EQ(run_bad_cli(L"--d1-decimation-stride 1001"), 2u);
    EXPECT_EQ(run_bad_cli(L"--initial-model ../escape --packages-dir \"" + std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR).wstring() +
                          L"\" --jobs-dir \"" + jobs_dir.wstring() + L"\""), 2u);

    // Start WITHOUT sim_disk_probe file first to prove fallback to real OS DefaultDiskSpaceProbe
    Subproc proc{};
    const std::wstring cmd = L"\"" + std::filesystem::path(ROBOTCONTROLLER_DAEMON_EXE).wstring() + L"\"" +
        L" --rep tcp://127.0.0.1:0 --pub tcp://127.0.0.1:0 --packages-dir \"" + std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR).wstring() + L"\"" +
        L" --jobs-dir \"" + jobs_dir.wstring() + L"\" --data-root \"" + data_dir.wstring() + L"\" --session-id sess_b11_cli" +
        L" --initial-model robot_package_e2_valid --d1-decimation-stride 1 --ready-file \"" + ready_file.wstring() +
        L"\" --stop-file \"" + stop_file.wstring() + L"\" --sim-pin-dir \"" + pin_dir.wstring() + L"\" --cycle-sleep-us 250";
    ASSERT_TRUE(SpawnWin32(cmd, proc));
    nlohmann::json rdoc;
    for (int i = 0; i < 400; ++i) {
        if (std::filesystem::exists(ready_file)) {
            std::ifstream in(ready_file, std::ios::binary);
            auto j = nlohmann::json::parse(in, nullptr, false);
            if (j.is_object() && j.contains("rep_endpoint")) { rdoc = std::move(j); break; }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(rdoc.is_object());
    zmq::context_t ctx(1);
    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0);
    req.set(zmq::sockopt::rcvtimeo, 3000);
    req.connect(rdoc["rep_endpoint"].get<std::string>());
    int64_t ts = 1;

    const auto dp_os = SendIpc(req, "GET_DATAPLANE_STATE", "dp0", ts)["payload"];
    EXPECT_TRUE(dp_os.value("configured", false) && dp_os.value("disk_probe_valid", false));

    WriteAtomicFile(pin_dir / "sim_disk_probe", "107374182400 53687091200\n");
    nlohmann::json dp_ok;
    for (int i = 0; i < 100; ++i) {
        dp_ok = SendIpc(req, "GET_DATAPLANE_STATE", "dp1", ts)["payload"];
        if (dp_ok.value("d1_records_written", 0ULL) > 0ULL && !dp_ok.value("d1_shedding_active", true)) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(dp_ok.value("disk_probe_valid", false) && !dp_ok.value("disk_warning_active", true) && !dp_ok.value("d1_shedding_active", true));
    EXPECT_NEAR(dp_ok.value("disk_usage_pct", 0.0), 50.0, 0.5);
    EXPECT_GT(dp_ok.value("d1_records_written", 0ULL), 0ULL);

    WriteAtomicFile(pin_dir / "sim_disk_probe", "107374182400 5368709120\n");
    { std::ofstream(pin_dir / "estop_assert", std::ios::binary | std::ios::trunc) << "1"; }
    nlohmann::json dp_full;
    for (int i = 0; i < 150; ++i) {
        dp_full = SendIpc(req, "GET_DATAPLANE_STATE", "dp2", ts)["payload"];
        if (dp_full.value("d1_shedding_active", false) && dp_full.value("dropped_d1_records", 0ULL) > 0ULL && dp_full.value("safety_events", 0ULL) >= 1ULL) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(dp_full.value("disk_probe_valid", false) && dp_full.value("disk_warning_active", false) &&
                dp_full.value("d1_shedding_active", false) && dp_full.value("safety_logging_protected", false));
    EXPECT_NEAR(dp_full.value("disk_usage_pct", 0.0), 95.0, 0.5);
    EXPECT_GT(dp_full.value("dropped_d1_records", 0ULL), 0ULL);

    // Numeric & malformed fail-closed cases for sim_disk_probe (avail>cap, cap==0, extra token, corrupt)
    for (const char* bad_probe : {"1000 2000\n", "0 0\n", "1000 500 extra\n", "CORRUPT_SAMPLE\n"}) {
        WriteAtomicFile(pin_dir / "sim_disk_probe", bad_probe);
        const auto dp_bad = SendIpc(req, "GET_DATAPLANE_STATE", "dpb", ts)["payload"];
        EXPECT_FALSE(dp_bad.value("disk_probe_valid", true));
        EXPECT_TRUE(dp_bad.value("disk_warning_active", false) && dp_bad.value("d1_shedding_active", false));
        EXPECT_EQ(dp_bad.value("disk_alert", ""), "DISK_WARNING");
    }

    req.close();
    { std::ofstream(stop_file, std::ios::binary) << "stop"; }
    ASSERT_EQ(WaitForSingleObject(proc.pi.hProcess, 8000), WAIT_OBJECT_0);
    DWORD exit_code = 99;
    ASSERT_TRUE(GetExitCodeProcess(proc.pi.hProcess, &exit_code));
    EXPECT_EQ(exit_code, 0u);
    std::vector<SafetyEventRecord> d10;
    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(data_dir / "sessions" / "sess_b11_cli" / "safety_events.jsonl", d10), LogStatus::OK);
    EXPECT_GE(d10.size(), 1u);
    EXPECT_TRUE(std::filesystem::exists(data_dir / "critical_safety.jsonl"));
#else
    GTEST_SKIP() << "Windows CreateProcessW CLI harness";
#endif
}

TEST(D3ClockSyncR3Test, PropertyMonotonicClockFuzzAndTiming) {
    const auto base = MakeScratch("prop");
    const auto jobs_dir = base / "jobs", data_dir = base / "data";
    std::filesystem::create_directories(jobs_dir);

    SessionEventLogger logger(data_dir);
    ASSERT_EQ(logger.OpenSession({"sess_b11_prop", "robot_package_e2_valid", "welding_torch", "op", "", 0, true}), LogStatus::OK);
    const uint64_t sess_start = logger.CurrentSummary().started_ts_ns;

    SimulatedFeedbackPort fb{};
    SimulatedWeldProcessPort wp{};
    wp.SetIgnitionDelayNs(2000000ULL);
    MotionSimRunner runner(fb, &logger);
    JobManager jobs(runner);
    const IpcWorkspaceConfig wsc{ROBOTCONTROLLER_FIXTURE_DIR, jobs_dir, {}};
    WeldWorkflowCoordinator coord(runner, jobs, wp, wsc, &logger);
    IpcDispatcher disp(runner, jobs, wsc, &logger);
    disp.SetWeldCoordinator(&coord);

    int64_t ts = 1;
    auto call = [&](const std::string& t, const nlohmann::json& p = nlohmann::json::object()) {
        const std::string raw = nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", t}, {"correlation_id", "p" + std::to_string(ts)},
                                               {"ts_ms", ts++}, {"payload", p}}.dump();
        return nlohmann::json::parse(disp.HandleRawRequest(raw), nullptr, false);
    };
    ASSERT_TRUE(call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}})["payload"].value("ok", false));
    ASSERT_TRUE(call("START_HOMING")["payload"].value("ok", false));
    ASSERT_EQ(runner.RunUntilSettled(10000), MotionStatus::OK);
    ASSERT_TRUE(call("RECORD_WAYPOINT", {{"kind", "JOINT"}, {"speed_scale", 0.25}})["payload"].value("ok", false));
    ASSERT_TRUE(call("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", 0.06}, {"speed_scale", 0.10}})["payload"].value("ok", false));
    ASSERT_EQ(runner.RunUntilSettled(10000), MotionStatus::OK);
    ASSERT_TRUE(call("RECORD_WAYPOINT", {{"kind", "JOINT"}, {"speed_scale", 0.25}})["payload"].value("ok", false));
    ASSERT_TRUE(call("SAVE_TEACH_PATH", {{"job_id", "p_job"}, {"clear_after_save", true}})["payload"].value("ok", false));
    ASSERT_TRUE(call("SET_WELD_RECIPE", {{"recipe_id", "r_p"}, {"wire_feed_mm_min", 5500.0}, {"voltage_v", 20.0},
                                         {"current_a", 160.0}, {"travel_speed_mm_s", 160.0}, {"preflow_ms", 2.0},
                                         {"crater_wire_feed_mm_min", 3500.0}, {"crater_voltage_v", 17.0},
                                         {"crater_fill_ms", 2.0}, {"postflow_ms", 2.0}})["payload"].value("ok", false));
    ASSERT_TRUE(call("SET_OPERATION_MODE", {{"mode", "AUTO"}})["payload"].value("ok", false));
    ASSERT_TRUE(call("LOAD_JOB", {{"job_id", "p_job"}})["payload"].value("ok", false));
    ASSERT_TRUE(call("START_JOB")["payload"].value("ok", false));
    ASSERT_EQ(call("WELD_ARC_START")["type"], "WELD_STATE");

    // Deterministic sim-clock phase progression without wall sleep
    bool reached_arc = false;
    for (int i = 0; i < 20; ++i) {
        if (jobs.State() == JobState::RUNNING) (void)jobs.StepJob();
        ASSERT_EQ(coord.StepWeldCycle(logger.NowNs()), LogStatus::OK);
        if (coord.ProcessController().State() == WeldState::ARC_ACTIVE) { reached_arc = true; break; }
    }
    EXPECT_TRUE(reached_arc);

    // Property (120 RNG transitions actively stepping jobs/runner for genuine fault->settle->ack->reweld coverage)
    std::mt19937_64 rng(0xB1101ULL);
    std::vector<double> step_us;
    step_us.reserve(1440);
    int ack_ok = 0;
    bool saw_live_cmd = false, saw_dry_cmd = false;
    for (int i = 0; i < 120; ++i) {
        switch (rng() % 5) {
            case 0: (void)call("WELD_ARC_START", {{"dry_run", (rng() % 2) == 0}}); break;
            case 1: (void)call("WELD_ARC_STOP"); break;
            case 2: wp.SetGasPressureOk((rng() % 3) != 0); break;
            case 3: wp.SetGasPressureOk(true);
                    if (call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}}).value("type", "") == "FAULT_ACKNOWLEDGED") ++ack_ok;
                    break;
            case 4: (void)call("LOAD_JOB", {{"job_id", "p_job"}}); (void)call("START_JOB"); break;
        }
        for (int c = 0; c < 12; ++c) {
            if (!coord.IsHoldingMotionForSeamEnd()) {
                if (jobs.State() == JobState::RUNNING || jobs.State() == JobState::PAUSING || jobs.State() == JobState::STOPPING) (void)jobs.StepJob();
                else if (runner.State() != RunnerState::FAULT_LATCHED) (void)runner.StepCycle();
            }
            const uint64_t hint = (c % 2 == 0) ? logger.NowNs() : 0ULL;
            const auto t0 = std::chrono::steady_clock::now();
            ASSERT_EQ(coord.StepWeldCycle(hint), LogStatus::OK);
            step_us.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
            const auto& cmd = coord.ProcessController().LastCommand();
            if (cmd.arc_enable_cmd) saw_live_cmd = true;
            if (cmd.dry_run_active) saw_dry_cmd = true;
            if (cmd.dry_run_active || coord.IsWeldFaultLatched()) EXPECT_FALSE(cmd.arc_enable_cmd);
        }
    }
    EXPECT_GT(ack_ok, 0);
    EXPECT_TRUE(saw_live_cmd && saw_dry_cmd);

    // Fuzz (200 iterations: backward/boundary log_ts_hint_ns + invalid initial_model_id / stride configs)
    for (int i = 0; i < 200; ++i) {
        const uint64_t bad_hint = (i % 4 == 0) ? 0ULL : (i % 4 == 1) ? 1ULL : (i % 4 == 2) ? (sess_start / 2ULL) : (logger.NowNs() - 500000ULL);
        ASSERT_EQ(coord.StepWeldCycle(bad_hint), LogStatus::OK);
        ControllerDaemonConfig fcfg{};
        fcfg.rep_endpoint = "tcp://127.0.0.1:0";
        fcfg.pub_endpoint = "tcp://127.0.0.1:0";
        fcfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR;
        fcfg.jobs_dir = jobs_dir;
        if (i % 5 == 4) { fcfg.d1_decimation_stride = (i % 2 == 0) ? 0u : (1001u + static_cast<uint32_t>(i)); }
        else {
            fcfg.initial_model_id = (i % 4 == 0) ? ("../m" + std::to_string(i))
                                  : (i % 4 == 1) ? "PRN"
                                  : (i % 4 == 2) ? std::string(140, 'a')
                                                 : ("bad id " + std::to_string(i));
        }
        EXPECT_EQ(ControllerDaemonHost(fcfg).StartAsync(), DaemonStatus::INVALID_CONFIG);
    }
    coord.SafeStopOnShutdown(true);
    ASSERT_EQ(logger.CloseSession(), LogStatus::OK);

    std::vector<WeldProcessRecord> d3;
    ASSERT_EQ(WeldProcessLogger::ReadRecordsJsonl(data_dir / "sessions" / "sess_b11_prop" / "weld_process.jsonl", d3), LogStatus::OK);
    ASSERT_GT(d3.size(), 10u);
    for (std::size_t i = 0; i < d3.size(); ++i) {
        EXPECT_GE(d3[i].ts_ns, sess_start);
        if (i > 0) EXPECT_GE(d3[i].ts_ns, d3[i - 1].ts_ns);
        if (d3[i].dry_run) EXPECT_FALSE(d3[i].arc_on);
    }
    std::sort(step_us.begin(), step_us.end());
    std::cout << "[B11U1_D3_SYNC_TIMING_US] count=" << step_us.size() << " ack_ok=" << ack_ok
              << " p50=" << step_us[step_us.size() / 2]
              << " p99=" << step_us[(step_us.size() * 99) / 100] << "\n";
    EXPECT_LT(step_us[(step_us.size() * 99) / 100], 50000.0);
}
