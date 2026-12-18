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
using robotcontroller::adapters::MailboxFeedbackPort;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;

std::atomic<uint64_t> g_u2_seq{1ULL};
std::filesystem::path MakeScratchDir(const std::string& tag) {
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
           ("e4u2_" + tag + "_" + std::to_string(robotcontroller::dataplane::DefaultMonotonicNowNs()) +
            "_" + std::to_string(g_u2_seq.fetch_add(1ULL)));
}
std::string MakeReq(const std::string& type, const std::string& cid, int64_t ts_ms,
                    const nlohmann::json& payload = nlohmann::json::object()) {
    return nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type},
                          {"correlation_id", cid}, {"ts_ms", ts_ms}, {"payload", payload}}.dump();
}
nlohmann::json EvalIpc(IpcDispatcher& disp, const std::string& type, const std::string& cid,
                       int64_t ts_ms, const nlohmann::json& payload = nlohmann::json::object()) {
    return nlohmann::json::parse(disp.HandleRawRequest(MakeReq(type, cid, ts_ms, payload)), nullptr, false);
}
nlohmann::json SendTcpReq(zmq::socket_t& req, const std::string& raw) {
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    const auto res = req.recv(rep, zmq::recv_flags::none);
    EXPECT_TRUE(res.has_value());
    return res.has_value() ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json{};
}

#ifdef _WIN32
struct SubprocessHandle {
    PROCESS_INFORMATION pi{}; bool started = false;
    ~SubprocessHandle() {
        if (started) {
            if (WaitForSingleObject(pi.hProcess, 0) == WAIT_TIMEOUT) TerminateProcess(pi.hProcess, 99);
            CloseHandle(pi.hThread); CloseHandle(pi.hProcess);
        }
    }
};
bool SpawnDaemonWin32(const std::wstring& cmdline, SubprocessHandle& out) {
    STARTUPINFOW si{}; si.cb = sizeof(si);
    std::vector<wchar_t> cmd(cmdline.begin(), cmdline.end()); cmd.push_back(L'\0');
    return CreateProcessW(nullptr, cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &out.pi) && (out.started = true);
}
#endif

TEST(IoRecoveryUnicodeR3Test, UnitEstopAndServoFaultPinReleasePreservesFaultLatchUntilExplicitAck) {
    MailboxFeedbackPort mb;
    ASSERT_TRUE(mb.StartWorker());
    const auto dir = MakeScratchDir("unit_io");
    MotionSimRunner runner(mb, nullptr, 250000000ULL);
    JobManager jobs(runner);
    IpcDispatcher disp(runner, jobs, {ROBOTCONTROLLER_FIXTURE_DIR, dir / "jobs"}, nullptr);

    ASSERT_TRUE(EvalIpc(disp, "SELECT_ROBOT_MODEL", "u2-sel", 1, {{"model_id", "robot_package_e2_valid"}})["payload"]["ok"].get<bool>());
    ASSERT_TRUE(EvalIpc(disp, "RECORD_WAYPOINT", "u2-wp1", 2, {{"kind", "JOINT"}, {"speed_scale", 0.20}})["payload"]["ok"].get<bool>());
    ASSERT_TRUE(EvalIpc(disp, "SAVE_TEACH_PATH", "u2-sav", 3, {{"job_id", "job_u2"}, {"clear_after_save", true}})["payload"]["ok"].get<bool>());
    ASSERT_TRUE(EvalIpc(disp, "SET_OPERATION_MODE", "u2-aut", 4, {{"mode", "AUTO"}})["payload"]["ok"].get<bool>());
    ASSERT_TRUE(EvalIpc(disp, "LOAD_JOB", "u2-ld0", 5, {{"job_id", "job_u2"}})["payload"]["ok"].get<bool>());
    EXPECT_EQ(jobs.State(), JobState::PREFLIGHT_OK);

    // 1) Physical E-stop pin assert -> latch FAULT_LATCHED -> release pin WITHOUT stepping -> estop_active clears immediately,
    //    drive_fault_* remain false, RunnerState stays FAULT_LATCHED blocking Jog/Homing/Job until 2-step ACKNOWLEDGE_SAFETY_FAULT!
    mb.SetHardwareEstop(true);
    EXPECT_EQ(runner.StepCycle(), MotionStatus::SAFETY_REJECTED);
    EXPECT_EQ(runner.State(), RunnerState::FAULT_LATCHED);
    auto io_assert = EvalIpc(disp, "GET_IO_STATE", "u2-io1", 6)["payload"];
    EXPECT_TRUE(io_assert["estop_active"].get<bool>());
    EXPECT_FALSE(io_assert.value("drive_fault_pin_active", true));
    EXPECT_FALSE(io_assert.value("drive_fault_latched", true));
    EXPECT_EQ(EvalIpc(disp, "ACKNOWLEDGE_SAFETY_FAULT", "u2-ack-blk1", 7, {{"operator_confirmed", true}})["payload"]["error_code"], "FAULT_LATCHED");

    mb.SetHardwareEstop(false);
    auto io_rel = EvalIpc(disp, "GET_IO_STATE", "u2-io2", 8)["payload"];
    EXPECT_FALSE(io_rel["estop_active"].get<bool>());
    EXPECT_FALSE(io_rel["drive_fault_active"].get<bool>());
    EXPECT_FALSE(io_rel.value("drive_fault_pin_active", true));
    EXPECT_FALSE(io_rel.value("drive_fault_latched", true));
    EXPECT_EQ(io_rel["safety_verdict"].get<int>(), RT_VERDICT_ACCEPT);

    // Crucial safety invariant: releasing E-stop pin MUST NOT clear RunnerState::FAULT_LATCHED or allow Jog/Homing/Job!
    EXPECT_EQ(runner.State(), RunnerState::FAULT_LATCHED);
    EXPECT_EQ(EvalIpc(disp, "START_JOB", "u2-st-blk", 9)["payload"]["error_code"], "FAULT_LATCHED");
    EXPECT_EQ(EvalIpc(disp, "LOAD_JOB", "u2-ld-blk", 10, {{"job_id", "job_u2"}})["payload"]["error_code"], "FAULT_LATCHED");
    EXPECT_EQ(EvalIpc(disp, "RESUME_JOB", "u2-rs-blk", 11)["payload"]["error_code"], "FAULT_LATCHED");
    EXPECT_EQ(EvalIpc(disp, "JOG_JOINT", "u2-jg-blk", 12, {{"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.10}})["payload"]["error_code"], "FAULT_LATCHED");
    EXPECT_EQ(EvalIpc(disp, "START_HOMING", "u2-hm-blk", 13, {{"speed_scale", 0.10}})["payload"]["error_code"], "FAULT_LATCHED");
    EXPECT_EQ(EvalIpc(disp, "ACKNOWLEDGE_SAFETY_FAULT", "u2-ack-nocf", 14, {{"operator_confirmed", false}})["payload"]["error_code"], "INVALID_PAYLOAD");

    const auto ack1 = EvalIpc(disp, "ACKNOWLEDGE_SAFETY_FAULT", "u2-ack-ok1", 15, {{"operator_confirmed", true}});
    ASSERT_TRUE(ack1["payload"]["ok"].get<bool>()) << ack1.dump();
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    EXPECT_EQ(jobs.State(), JobState::FAULTED);
    EXPECT_EQ(EvalIpc(disp, "RESUME_JOB", "u2-no-autoresume", 16)["payload"]["error_code"], "FAULT_LATCHED");
    ASSERT_TRUE(EvalIpc(disp, "SET_OPERATION_MODE", "u2-t1", 17, {{"mode", "MANUAL_T1"}})["payload"]["ok"].get<bool>());

    // 2) Physical Servo Fault pin assert -> latch -> release pin -> drive_fault_pin_active==false while drive_fault_latched==true -> Ack clears latch!
    mb.SetHardwareServoFault(true);
    EXPECT_EQ(runner.StepCycle(), MotionStatus::SAFETY_REJECTED);
    EXPECT_EQ(runner.State(), RunnerState::FAULT_LATCHED);
    auto io_sf_on = EvalIpc(disp, "GET_IO_STATE", "u2-io3", 18)["payload"];
    EXPECT_TRUE(io_sf_on["drive_fault_active"].get<bool>());
    EXPECT_TRUE(io_sf_on.value("drive_fault_pin_active", false));
    EXPECT_TRUE(io_sf_on.value("drive_fault_latched", false));
    EXPECT_EQ(EvalIpc(disp, "ACKNOWLEDGE_SAFETY_FAULT", "u2-ack-blk2", 19, {{"operator_confirmed", true}})["payload"]["error_code"], "FAULT_LATCHED");

    mb.SetHardwareServoFault(false);
    auto io_sf_rel = EvalIpc(disp, "GET_IO_STATE", "u2-io4", 20)["payload"];
    EXPECT_FALSE(io_sf_rel.value("drive_fault_pin_active", true));
    EXPECT_TRUE(io_sf_rel.value("drive_fault_latched", false));
    EXPECT_TRUE(io_sf_rel["drive_fault_active"].get<bool>());
    EXPECT_EQ(runner.State(), RunnerState::FAULT_LATCHED);

    const auto ack2 = EvalIpc(disp, "ACKNOWLEDGE_SAFETY_FAULT", "u2-ack-ok2", 21, {{"operator_confirmed", true}});
    ASSERT_TRUE(ack2["payload"]["ok"].get<bool>()) << ack2.dump();
    auto io_clean = EvalIpc(disp, "GET_IO_STATE", "u2-io5", 22)["payload"];
    EXPECT_FALSE(io_clean["drive_fault_active"].get<bool>());
    EXPECT_FALSE(io_clean.value("drive_fault_pin_active", true));
    EXPECT_FALSE(io_clean.value("drive_fault_latched", true));
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    mb.StopWorker();
}

TEST(IoRecoveryUnicodeR3Test, PropertyRandomPinTransitionsNeverBypassExplicitAck) {
    MailboxFeedbackPort mb;
    ASSERT_TRUE(mb.StartWorker());
    const auto dir = MakeScratchDir("prop_io");
    MotionSimRunner runner(mb, nullptr, 250000000ULL);
    JobManager jobs(runner);
    IpcDispatcher disp(runner, jobs, {ROBOTCONTROLLER_FIXTURE_DIR, dir / "jobs"}, nullptr);
    ASSERT_TRUE(EvalIpc(disp, "SELECT_ROBOT_MODEL", "p-sel", 1, {{"model_id", "robot_package_e2_valid"}})["payload"]["ok"].get<bool>());

    std::mt19937 rng(0xE4025AFEu);
    bool estop_pin = false, fault_pin = false;
    for (int step = 0; step < 1000; ++step) {
        const uint32_t op = rng() % 6u;
        const bool was_faulted = (runner.State() == RunnerState::FAULT_LATCHED);
        bool did_confirmed_ack = false;
        if (op == 0u) { estop_pin = !estop_pin; mb.SetHardwareEstop(estop_pin); }
        else if (op == 1u) { fault_pin = !fault_pin; mb.SetHardwareServoFault(fault_pin); }
        else if (op == 2u) { (void)runner.StepCycle(); }
        else if (op == 3u) { (void)EvalIpc(disp, "JOG_JOINT", "p-jg", step + 2, {{"joint_idx", 0}, {"delta_rad", 0.01}, {"speed_scale", 0.10}}); }
        else if (op == 4u) { (void)EvalIpc(disp, "ACKNOWLEDGE_SAFETY_FAULT", "p-bad", step + 2, {{"operator_confirmed", false}}); }
        else {
            const auto rep = EvalIpc(disp, "ACKNOWLEDGE_SAFETY_FAULT", "p-ack", step + 2, {{"operator_confirmed", true}});
            if (estop_pin || fault_pin) EXPECT_FALSE(rep["payload"].value("ok", false));
            did_confirmed_ack = rep["payload"].value("ok", false);
        }
        const auto io = runner.ReadIoState();
        EXPECT_EQ(io.estop_active, estop_pin);
        EXPECT_EQ(io.drive_fault_pin_active, fault_pin);
        if (was_faulted && !did_confirmed_ack) EXPECT_EQ(runner.State(), RunnerState::FAULT_LATCHED);
    }
    mb.StopWorker();
}

TEST(IoRecoveryUnicodeR3Test, SubprocessUnicodePackagesDirSimPinsAndFuzz) {
#ifdef _WIN32
    const auto base = MakeScratchDir("sub_unicode") / std::filesystem::u8path("x\xC6\xB0\xE1\xBB\x9Fng_h\xC3\xA0n_vi\xE1\xBB\x87t");
    const auto pkg_dir = base / std::filesystem::u8path("g\xC3\xB3i_robot_vi\xE1\xBB\x87t");
    const auto jobs_dir = base / "jobs", tools_dir = base / "tools", pins_dir = base / "pins";
    const auto ready_file = base / "ready.json", stop_file = base / "stop.flag";
    std::filesystem::create_directories(pkg_dir); std::filesystem::create_directories(pins_dir);
    std::filesystem::copy_file(std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml", pkg_dir / "robot_vi_6r.yaml");

    const std::wstring cmd = L"\"" + std::filesystem::path(ROBOTCONTROLLER_DAEMON_EXE).wstring() + L"\"" +
        L" --rep tcp://127.0.0.1:0 --pub tcp://127.0.0.1:0 --packages-dir \"" + pkg_dir.wstring() + L"\"" +
        L" --jobs-dir \"" + jobs_dir.wstring() + L"\" --tools-dir \"" + tools_dir.wstring() + L"\"" +
        L" --ready-file \"" + ready_file.wstring() + L"\" --stop-file \"" + stop_file.wstring() + L"\"" +
        L" --sim-pin-dir \"" + pins_dir.wstring() + L"\" --cycle-sleep-us 500 --pub-heartbeat-cycles 20";

    SubprocessHandle proc{};
    ASSERT_TRUE(SpawnDaemonWin32(cmd, proc));
    nlohmann::json ready_doc;
    for (int i = 0; i < 400; ++i) {
        if (std::filesystem::exists(ready_file)) {
            std::ifstream in(ready_file, std::ios::binary);
            auto parsed = nlohmann::json::parse(in, nullptr, false);
            if (parsed.is_object() && parsed.contains("rep_endpoint")) { ready_doc = std::move(parsed); break; }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(ready_doc.is_object());

    zmq::context_t ctx(1);
    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000);
    req.connect(ready_doc["rep_endpoint"].get<std::string>());

    const auto cat = SendTcpReq(req, MakeReq("GET_ROBOT_CATALOG", "s-cat", 1));
    ASSERT_TRUE(cat["payload"].value("ok", false)) << cat.dump();
    ASSERT_EQ(cat["payload"]["models"].size(), 1u);
    EXPECT_EQ(cat["payload"]["models"][0]["model_id"], "robot_vi_6r");
    ASSERT_TRUE(SendTcpReq(req, MakeReq("SELECT_ROBOT_MODEL", "s-sel", 2, {{"model_id", "robot_vi_6r"}}))["payload"].value("ok", false));

    { std::ofstream(pins_dir / "estop_assert", std::ios::binary) << "1"; }
    for (int i = 0; i < 150; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        if (SendTcpReq(req, MakeReq("GET_IO_STATE", "s-es1", 10 + i))["payload"].value("estop_active", false)) break;
    }
    EXPECT_TRUE(SendTcpReq(req, MakeReq("GET_IO_STATE", "s-es1b", 200))["payload"].value("estop_active", false));
    { std::ofstream(pins_dir / "estop_release", std::ios::binary) << "1"; }
    bool es_cleared = false;
    for (int i = 0; i < 150; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        const auto io = SendTcpReq(req, MakeReq("GET_IO_STATE", "s-es2", 210 + i))["payload"];
        if (!io.value("estop_active", true) && !io.value("drive_fault_active", true)) { es_cleared = true; break; }
    }
    ASSERT_TRUE(es_cleared);
    EXPECT_EQ(SendTcpReq(req, MakeReq("GET_STATUS", "s-st1", 400))["payload"]["runner_state"], "FAULT_LATCHED");
    ASSERT_TRUE(SendTcpReq(req, MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "s-ack1", 401, {{"operator_confirmed", true}}))["payload"].value("ok", false));

    { std::ofstream(pins_dir / "fault_assert", std::ios::binary) << "1"; }
    bool flt_on = false;
    for (int i = 0; i < 150; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        if (SendTcpReq(req, MakeReq("GET_IO_STATE", "s-fl1", 410 + i))["payload"].value("drive_fault_pin_active", false)) { flt_on = true; break; }
    }
    ASSERT_TRUE(flt_on);
    EXPECT_FALSE(SendTcpReq(req, MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "s-ack-blk", 570, {{"operator_confirmed", true}}))["payload"].value("ok", false));
    { std::ofstream(pins_dir / "fault_release", std::ios::binary) << "1"; }
    bool flt_pin_cleared = false;
    for (int i = 0; i < 150; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        const auto io = SendTcpReq(req, MakeReq("GET_IO_STATE", "s-fl2", 580 + i))["payload"];
        if (!io.value("drive_fault_pin_active", true) && io.value("drive_fault_latched", false)) { flt_pin_cleared = true; break; }
    }
    ASSERT_TRUE(flt_pin_cleared);
    ASSERT_TRUE(SendTcpReq(req, MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "s-ack2", 740, {{"operator_confirmed", true}}))["payload"].value("ok", false));
    EXPECT_EQ(SendTcpReq(req, MakeReq("GET_STATUS", "s-st2", 741))["payload"]["runner_state"], "IDLE");

    // Seeded PRNG multi-variant IPC fuzz (malformed JSON, type confusion, traversal/DOS model_id, spoofed safety overrides)
    std::mt19937 fz_rng(0xE402F055u);
    const char* const kSpoofs[] = {"CLEAR_DRIVE_FAULT", "RESET_ESTOP", "BYPASS_SHIELD", "OVERRIDE_SAFETY"};
    for (int i = 0; i < 300; ++i) {
        const uint32_t kind = fz_rng() % 5u;
        const std::string bad = (kind == 0u) ? "{corrupt_" + std::to_string(fz_rng())
            : (kind == 1u) ? MakeReq(kSpoofs[i & 3], "fz-sp-" + std::to_string(i), 800 + i)
            : (kind == 2u) ? MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "fz-ak-" + std::to_string(i), 800 + i, {{"operator_confirmed", nlohmann::json::array({i})}})
            : (kind == 3u) ? MakeReq("SELECT_ROBOT_MODEL", "fz-md-" + std::to_string(i), 800 + i, {{"model_id", (i & 1) ? "../escape" : "CON"}})
                           : R"({"schema_version":"ipc/2.0","type":"GET_IO_STATE","correlation_id":"fz","ts_ms":1,"payload":{}})";
        EXPECT_EQ(SendTcpReq(req, bad)["type"], "ERROR");
    }
    EXPECT_EQ(SendTcpReq(req, MakeReq("PING", "post-fz", 1200))["type"], "PONG");
    req.close();
    { std::ofstream(stop_file, std::ios::binary) << "stop"; }
    ASSERT_EQ(WaitForSingleObject(proc.pi.hProcess, 8000), WAIT_OBJECT_0);
    DWORD exit_code = 99;
    ASSERT_TRUE(GetExitCodeProcess(proc.pi.hProcess, &exit_code));
    EXPECT_EQ(exit_code, 0u);
#else
    GTEST_SKIP() << "Windows CreateProcessW harness; POSIX subprocess harness tracked under PENDING_LINUX_HW";
#endif
}

TEST(IoRecoveryUnicodeR3Test, TimingIoSnapshotSimPinLoopAndIpcRoundTripLatency) {
    const auto dir = MakeScratchDir("timing_io");
    const auto pins_dir = dir / "pins";
    std::filesystem::create_directories(pins_dir);

    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0"; cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR; cfg.jobs_dir = dir / "jobs"; cfg.sim_pin_dir = pins_dir;
    cfg.cycle_sleep_us = 500; cfg.pub_heartbeat_cycles = 50;
    ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);

    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000);
    req.connect(host.BoundRepEndpoint());
    ASSERT_TRUE(SendTcpReq(req, MakeReq("SELECT_ROBOT_MODEL", "t-sel", 1, {{"model_id", "robot_package_e2_valid"}}))["payload"].value("ok", false));

    std::vector<double> snap_us(1000), ipc_rtt_us(300);
    for (double& s : snap_us) {
        const auto t0 = std::chrono::steady_clock::now();
        EXPECT_FALSE(host.FeedbackPort().ReadIoSnapshot().estop_active);
        s = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    }
    for (std::size_t i = 0; i < ipc_rtt_us.size(); ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_TRUE(SendTcpReq(req, MakeReq("GET_IO_STATE", "t-rtt-" + std::to_string(i), static_cast<int64_t>(10 + i)))["payload"].value("ok", false));
        ipc_rtt_us[i] = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    }
    const uint64_t sim_pin_cycles = host.CompletedCycles();
    req.close();
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);

    std::sort(snap_us.begin(), snap_us.end());
    std::sort(ipc_rtt_us.begin(), ipc_rtt_us.end());
    std::printf("[IO_RECOVERY_TIMING_US] snap_p50=%.2f snap_p99=%.2f rtt_p50=%.1f rtt_p99=%.1f sim_pin_cycles=%llu\n",
                snap_us[500], snap_us[990], ipc_rtt_us[150], ipc_rtt_us[297], static_cast<unsigned long long>(sim_pin_cycles));
    EXPECT_GT(sim_pin_cycles, 0ULL);
    EXPECT_LT(snap_us[990], 500.0);
    EXPECT_LT(ipc_rtt_us[150], 10000.0);
}
}  // namespace
