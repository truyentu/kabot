#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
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
using robotcontroller::dataplane::OperatorEvent;
using robotcontroller::dataplane::SafetyEventRecord;
using robotcontroller::dataplane::SessionEventLogger;
using robotcontroller::dataplane::UiEvent;
using namespace robotcontroller::ipc;

std::atomic<uint64_t> g_u7_seq{1ULL};
std::filesystem::path MakeScratchDir(const std::string& tag) {
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
           ("e3u7_" + tag + "_" + std::to_string(robotcontroller::dataplane::DefaultMonotonicNowNs()) +
            "_" + std::to_string(g_u7_seq.fetch_add(1ULL)));
}
std::string MakeReq(const std::string& type, const std::string& cid, int64_t ts_ms,
                    const nlohmann::json& payload = nlohmann::json::object()) {
    return nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type},
                          {"correlation_id", cid}, {"ts_ms", ts_ms}, {"payload", payload}}.dump();
}
nlohmann::json SendTcpReq(zmq::socket_t& req, const std::string& raw) {
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    const auto res = req.recv(rep, zmq::recv_flags::none);
    EXPECT_TRUE(res.has_value());
    return res.has_value() ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json{};
}
nlohmann::json SendTcpOk(zmq::socket_t& req, const std::string& raw) {
    auto r = SendTcpReq(req, raw);
    EXPECT_TRUE(r.is_object() && r["payload"].value("ok", false)) << r.dump();
    return r;
}

#ifdef _WIN32
struct SubprocessHandle {
    PROCESS_INFORMATION pi{};
    bool started = false;
    ~SubprocessHandle() {
        if (started) {
            if (WaitForSingleObject(pi.hProcess, 0) == WAIT_TIMEOUT) TerminateProcess(pi.hProcess, 99);
            CloseHandle(pi.hThread);
            CloseHandle(pi.hProcess);
        }
    }
};
bool SpawnDaemonWin32(const std::wstring& cmdline, SubprocessHandle& out) {
    STARTUPINFOW si{};
    si.cb = sizeof(si);
    std::vector<wchar_t> mutable_cmd(cmdline.begin(), cmdline.end());
    mutable_cmd.push_back(L'\0');
    if (!CreateProcessW(nullptr, mutable_cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW,
                        nullptr, nullptr, &si, &out.pi)) return false;
    out.started = true;
    return true;
}
#endif

TEST(DaemonOutOfProcessTest, ConfigGuardsEarlyStopReadyCollisionAndInProcessLifecycle) {
    const auto dir = MakeScratchDir("unit_guards");
    std::filesystem::create_directories(dir);
    EXPECT_EQ(ControllerDaemonHost({}).RunBlocking(), DaemonStatus::INVALID_CONFIG);

    const auto existing_ready = dir / "already_exists.json";
    { std::ofstream(existing_ready, std::ios::binary) << "{}"; }
    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR;
    cfg.jobs_dir = dir / "jobs";
    cfg.ready_file = existing_ready;
    EXPECT_EQ(ControllerDaemonHost(cfg).StartAsync(), DaemonStatus::READY_FILE_ERROR);

    // Pre-start RequestStop() must NOT be wiped out by RunBlocking()!
    ControllerDaemonConfig early_cfg = cfg;
    early_cfg.ready_file = dir / "early_ready.json";
    ControllerDaemonHost early_host(early_cfg);
    early_host.RequestStop();
    EXPECT_EQ(early_host.RunBlocking(), DaemonStatus::OK);
    EXPECT_EQ(early_host.CompletedCycles(), 0ULL);

    cfg.ready_file = dir / "async_ready.json";
    cfg.cycle_sleep_us = 500;
    cfg.pub_heartbeat_cycles = 10;
    ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
    EXPECT_TRUE(host.IsRunning());
    zmq::context_t ctx(1);
    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 2000);
    req.connect(host.BoundRepEndpoint());
    EXPECT_EQ(SendTcpOk(req, MakeReq("PING", "inproc-1", 1))["type"], "PONG");
    EXPECT_EQ(host.StartAsync(), DaemonStatus::ALREADY_RUNNING);
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
    EXPECT_FALSE(host.IsRunning());
    EXPECT_TRUE(host.BoundRepEndpoint().empty());

#ifdef _WIN32
    SubprocessHandle bad_cli{};
    ASSERT_TRUE(SpawnDaemonWin32(L"\"" + std::filesystem::path(ROBOTCONTROLLER_DAEMON_EXE).wstring() + L"\" --unknown-flag", bad_cli));
    ASSERT_EQ(WaitForSingleObject(bad_cli.pi.hProcess, 5000), WAIT_OBJECT_0);
    DWORD bad_code = 0;
    ASSERT_TRUE(GetExitCodeProcess(bad_cli.pi.hProcess, &bad_code));
    EXPECT_EQ(bad_code, 2u);
#endif
}

TEST(DaemonOutOfProcessTest, RealSubprocessUnicodeTcpHeartbeatHomingWatchdogEstopFuzzAndActiveShutdown) {
#ifdef _WIN32
    const auto dir = MakeScratchDir("sub") / std::filesystem::path(L"xưởng_hàn_việt");
    const auto jobs_dir = dir / "jobs", tools_dir = dir / "tools", logs_dir = dir / "logs", pins_dir = dir / "pins";
    const auto ready_file = dir / "daemon_ready.json", stop_file = dir / "daemon_stop.flag";
    std::filesystem::create_directories(pins_dir);

    const std::filesystem::path exe_path(ROBOTCONTROLLER_DAEMON_EXE);
    ASSERT_TRUE(std::filesystem::exists(exe_path));
    const std::wstring cmd = L"\"" + exe_path.wstring() + L"\"" +
        L" --rep tcp://127.0.0.1:0 --pub tcp://127.0.0.1:0" +
        L" --packages-dir \"" + std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR).wstring() + L"\"" +
        L" --jobs-dir \"" + jobs_dir.wstring() + L"\" --tools-dir \"" + tools_dir.wstring() + L"\"" +
        L" --data-root \"" + logs_dir.wstring() + L"\" --session-id e3u7_proc_s1" +
        L" --ready-file \"" + ready_file.wstring() + L"\" --stop-file \"" + stop_file.wstring() + L"\"" +
        L" --sim-pin-dir \"" + pins_dir.wstring() + L"\" --cycle-sleep-us 500 --pub-heartbeat-cycles 20";

    SubprocessHandle proc{};
    ASSERT_TRUE(SpawnDaemonWin32(cmd, proc));
    nlohmann::json ready_doc;
    for (int i = 0; i < 400; ++i) {
        if (std::filesystem::exists(ready_file)) {
            std::ifstream in(ready_file, std::ios::binary);
            if (in.is_open()) {
                auto parsed = nlohmann::json::parse(in, nullptr, false);
                if (parsed.is_object() && parsed.contains("rep_endpoint")) { ready_doc = std::move(parsed); break; }
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(ready_doc.is_object());
    EXPECT_EQ(ready_doc.value("session_id", ""), "e3u7_proc_s1");
    EXPECT_GT(ready_doc.value("pid", uint64_t{0}), 0ULL);
    const std::string rep_ep = ready_doc.value("rep_endpoint", ""), pub_ep = ready_doc.value("pub_endpoint", "");
    ASSERT_FALSE(rep_ep.empty()); ASSERT_FALSE(pub_ep.empty());

    zmq::context_t ctx(1);
    zmq::socket_t req(ctx, zmq::socket_type::req), sub(ctx, zmq::socket_type::sub);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000);
    sub.set(zmq::sockopt::linger, 0); sub.set(zmq::sockopt::subscribe, "");
    req.connect(rep_ep); sub.connect(pub_ep);

    bool got_hb = false;
    for (int i = 0; i < 100 && !got_hb; ++i) {
        zmq::pollitem_t item{sub.handle(), 0, ZMQ_POLLIN, 0};
        zmq::poll(&item, 1, std::chrono::milliseconds(20));
        if (item.revents & ZMQ_POLLIN) {
            zmq::message_t m;
            while (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {
                const auto j = nlohmann::json::parse(m.to_string(), nullptr, false);
                if (j.is_object() && j.value("type", "") == "STATUS") got_hb = true;
            }
        }
    }
    EXPECT_TRUE(got_hb);

    ASSERT_FALSE(SendTcpOk(req, MakeReq("GET_ROBOT_CATALOG", "p-cat", 1))["payload"]["models"].empty());
    SendTcpOk(req, MakeReq("SELECT_ROBOT_MODEL", "p-sel", 2, {{"model_id", "robot_package_e2_valid"}}));
    SendTcpOk(req, MakeReq("JOG_JOINT", "p-jg0", 3, {{"joint_idx", 0}, {"delta_rad", 0.015}, {"speed_scale", 0.25}}));
    bool jog0_settled = false;
    for (int i = 0; i < 400; ++i) {
        SendTcpOk(req, MakeReq("JOG_KEEPALIVE", "p-ka0", 4 + i));
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        if (SendTcpOk(req, MakeReq("GET_STATUS", "p-st0", 4 + i))["payload"]["runner_state"] == "IDLE") { jog0_settled = true; break; }
    }
    ASSERT_TRUE(jog0_settled);
    SendTcpOk(req, MakeReq("START_HOMING", "p-hm", 500, {{"speed_scale", 0.25}}));
    bool homed = false;
    for (int i = 0; i < 400; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        const auto st = SendTcpOk(req, MakeReq("GET_STATUS", "p-st-hm", 501 + i));
        if (st["payload"]["runner_state"] == "IDLE" && st["payload"]["is_homed"].get<bool>()) { homed = true; break; }
    }
    ASSERT_TRUE(homed);

    // Abrupt disconnect during JOG_JOINT(0.35 rad) -> deadman watchdog arrests motion far before +0.35 goal!
    const double q1_before = SendTcpOk(req, MakeReq("GET_JOINT_POSITIONS", "p-jp0", 590))["payload"]["q_rad"][1].get<double>();
    {
        zmq::socket_t transient_req(ctx, zmq::socket_type::req);
        transient_req.set(zmq::sockopt::linger, 0); transient_req.set(zmq::sockopt::rcvtimeo, 2000);
        transient_req.connect(rep_ep);
        SendTcpOk(transient_req, MakeReq("JOG_JOINT", "p-drop", 600, {{"joint_idx", 1}, {"delta_rad", 0.35}, {"speed_scale", 0.25}}));
        transient_req.close();
    }
    bool settled_drop = false;
    for (int i = 0; i < 200; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        if (SendTcpOk(req, MakeReq("GET_STATUS", "p-st-drop", 610 + i))["payload"]["runner_state"] == "IDLE") { settled_drop = true; break; }
    }
    ASSERT_TRUE(settled_drop);
    const auto jp_stopped = SendTcpOk(req, MakeReq("GET_JOINT_POSITIONS", "p-jp-stop", 820));
    EXPECT_LT(jp_stopped["payload"]["q_rad"][1].get<double>(), q1_before + 0.15);
    for (const auto& v : jp_stopped["payload"]["qd_rad_s"]) EXPECT_NEAR(v.get<double>(), 0.0, 1e-9);

    // Physical E-stop pin -> latches FAULT_LATCHED & broadcasts SAFETY_EVENT on SUB!
    { std::ofstream(pins_dir / "estop_assert", std::ios::binary) << "1"; }
    bool fault_seen = false, safety_pub_seen = false;
    for (int i = 0; i < 150 && (!fault_seen || !safety_pub_seen); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        if (SendTcpOk(req, MakeReq("GET_STATUS", "p-st-es", 830 + i))["payload"]["runner_state"] == "FAULT_LATCHED") fault_seen = true;
        zmq::message_t m;
        while (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {
            const auto j = nlohmann::json::parse(m.to_string(), nullptr, false);
            if (j.is_object() && j.value("type", "") == "SAFETY_EVENT" && j["payload"].value("violation_code", 0) == RT_V_ESTOP) safety_pub_seen = true;
        }
    }
    ASSERT_TRUE(fault_seen);
    EXPECT_TRUE(safety_pub_seen);
    EXPECT_EQ(SendTcpReq(req, MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "p-ack-early", 990, {{"operator_confirmed", true}}))["payload"].value("error_code", ""), "FAULT_LATCHED");

    { std::ofstream(pins_dir / "estop_release", std::ios::binary) << "1"; }
    bool acked = false;
    for (int i = 0; i < 100 && !acked; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        if (SendTcpReq(req, MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "p-ack-ok", 1000 + i, {{"operator_confirmed", true}}))["payload"].value("ok", false)) acked = true;
    }
    ASSERT_TRUE(acked);

    // 500-iteration TCP Fuzz -> verify subprocess stays alive with explicit PING -> PONG + Timing
    std::mt19937 rng(0xE307DA30u);
    for (int i = 0; i < 500; ++i) {
        std::string raw = (i % 4 == 0) ? "{malformed_" + std::to_string(rng())
                        : (i % 4 == 1) ? R"({"schema_version":"ipc/9.0","type":"PING","correlation_id":"fz","ts_ms":1,"payload":{}})"
                        : (i % 4 == 2) ? MakeReq("CLEAR_E_STOP", "fz-sp-" + std::to_string(i), 1200 + i)
                                       : MakeReq("SET_SPEED_OVERRIDE", "fz-ov-" + std::to_string(i), 1200 + i, {{"override_pct", -9.0}});
        EXPECT_EQ(SendTcpReq(req, raw)["type"], "ERROR");
    }
    EXPECT_EQ(SendTcpOk(req, MakeReq("PING", "post-fuzz-ping", 1800))["type"], "PONG");

    std::vector<uint64_t> rtt_ns(200);
    for (std::size_t i = 0; i < rtt_ns.size(); ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        (void)SendTcpOk(req, MakeReq("GET_STATUS", "bm-" + std::to_string(i), static_cast<int64_t>(2000 + i)));
        rtt_ns[i] = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0).count());
    }
    std::sort(rtt_ns.begin(), rtt_ns.end());
    std::cout << "[E3U7_CROSSPROC_RTT_NS] p50=" << rtt_ns[rtt_ns.size() / 2] << " p99=" << rtt_ns[(rtt_ns.size() * 99) / 100] << "\n";
    EXPECT_LT(rtt_ns[rtt_ns.size() / 2], 10000000ULL);

    // Trigger stop_file WHILE actively JOGGING -> exercises ShutdownOnOwnerThread RequestHoldStop("daemon_shutdown") + deceleration!
    SendTcpOk(req, MakeReq("JOG_JOINT", "p-jg-shut", 3000, {{"joint_idx", 2}, {"delta_rad", 0.30}, {"speed_scale", 0.25}}));
    req.close(); sub.close();
    { std::ofstream(stop_file, std::ios::binary) << "stop"; }
    ASSERT_EQ(WaitForSingleObject(proc.pi.hProcess, 8000), WAIT_OBJECT_0);
    DWORD exit_code = 99;
    ASSERT_TRUE(GetExitCodeProcess(proc.pi.hProcess, &exit_code));
    EXPECT_EQ(exit_code, 0u);

    const auto sess_dir = logs_dir / "sessions" / "e3u7_proc_s1";
    ASSERT_TRUE(std::filesystem::exists(sess_dir / "summary.json"));
    ASSERT_TRUE(std::filesystem::exists(sess_dir / "meta.json"));
    {
        std::ifstream meta_in(sess_dir / "meta.json", std::ios::binary);
        EXPECT_EQ(nlohmann::json::parse(meta_in, nullptr, false).value("status", ""), "closed");
    }
    std::vector<OperatorEvent> op_recs; std::vector<UiEvent> ui_recs; std::vector<SafetyEventRecord> crit_recs;
    ASSERT_EQ(SessionEventLogger::ReadOperatorEventsJsonl(sess_dir / "operator_events.jsonl", op_recs), robotcontroller::dataplane::LogStatus::OK);
    ASSERT_EQ(SessionEventLogger::ReadUiEventsJsonl(sess_dir / "ui_events.jsonl", ui_recs), robotcontroller::dataplane::LogStatus::OK);
    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(logs_dir / "critical_safety.jsonl", crit_recs), robotcontroller::dataplane::LogStatus::OK);
    bool saw_wd = false, saw_ack = false, saw_shut = false;
    for (const auto& op : op_recs) {
        if (op.event == "jog_watchdog_hold") saw_wd = true;
        if (op.event == "safety_fault_acknowledged") saw_ack = true;
        if (op.reason == "daemon_shutdown") saw_shut = true;
    }
    EXPECT_TRUE(saw_wd); EXPECT_TRUE(saw_ack); EXPECT_TRUE(saw_shut);
    EXPECT_FALSE(ui_recs.empty());
    ASSERT_FALSE(crit_recs.empty());
    EXPECT_EQ(crit_recs.back().violation_code, RT_V_ESTOP);
#else
    GTEST_SKIP() << "Windows CreateProcessW harness; POSIX subprocess harness tracked under PENDING_LINUX_HW";
#endif
}
}  // namespace
